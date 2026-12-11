//============================================================================
//  chaknpop_video - Chack'n Pop video: 32 x 32 text tilemap (8 x 8, 2 bpp), 48 sprites (16 x 16, 2 bpp) and four 1 bpp
//  bitmap planes ORed into the pen, 1024-entry palette from two 4-bit PROMs (bits 7-0 = BB GGG RRR).
//  Copyright (C) 2026 Rodimus
//  Based on MAME chaknpop.cpp (BUT, BSD-3-Clause)
//
//  Line engine: output line ny is rendered during line ny - 1 into the pixel line buffer (colour bytes), then shown.
//  Source row y = ny (CRT flip: 255 - ny), source column x = ox (CRT flip: 255 - ox), in the 256 x 256 frame:
//    1. colour attributes 01 / 0B; 48 sprites in RAM order (later over earlier) into the sprite line buffer
//       ({colour, pen}, pen 0 = none);
//    2. 32 groups of 8 pixels: text tile code, its two plane bytes, the four bitmap bytes; per pixel the sprite buffer
//       (read, then cleared), pen = sprite pen if any else tile pen, OR bitmap bits, then both PROMs.
//  gfxmode: [0] flip x, [1] flip y (tilemap mirrored, sprites flipped, bitmap mirrored), [5] / [7] tile banks.
//  Pools: video ROM store vs0 = plane 0, vs1 = plane 1 (sprites 0000 / 2000, chars 4000 / 6000), PROM block (prom 1
//  000-3FF, prom 2 400-7FF), RAM blocks 1 (bitmap), 2 (attributes / sprites), 6 (text), 7 (pixel line buffer, two
//  lines), 8 (sprite line buffer).
//============================================================================

module chaknpop_video
(
    input  logic        clk,
    input  logic        rst,
    input  logic        pix_ce,
    input  logic        sol,
    input  logic  [8:0] hcnt,
    input  logic  [7:0] vcnt,
    input  logic        crt_flip,
    input  logic  [7:0] gfxmode,
    input  logic  [8:0] hs_start,
    input  logic  [8:0] vs_start,

    output logic [14:0] vram_a,
    input  logic  [7:0] vram_q,
    output logic  [9:0] tx_a,
    input  logic  [7:0] tx_q,
    output logic  [7:0] spr_a,
    input  logic  [7:0] spr_q,
    output logic  [7:0] sb_wa,
    output logic  [7:0] sb_wd,
    output logic        sb_we,
    output logic  [7:0] sb_ra,
    input  logic  [7:0] sb_q,
    output logic  [8:0] pb_wa,
    output logic  [7:0] pb_wd,
    output logic        pb_we,
    output logic  [8:0] pb_ra,
    input  logic  [7:0] pb_q,
    output logic [10:0] prom_a,
    input  logic  [7:0] prom_d,
    output logic [16:0] vs0_a,
    input  logic  [7:0] vs0_d,
    output logic [16:0] vs1_a,
    input  logic  [7:0] vs1_d,

    output logic  [7:0] video_r,
    output logic  [7:0] video_g,
    output logic  [7:0] video_b,
    output logic        video_hs,
    output logic        video_vs,
    output logic        video_hblank,
    output logic        video_vblank
);

typedef enum logic [4:0] {
    S_IDLE, S_AT0, S_AT1, S_AT2, S_SP0, S_SP1, S_SP2, S_SP3, S_SP4, S_SR0, S_SR1, S_SR2, S_SW,
    S_CG0, S_CG1, S_CG2, S_CG3, S_CG4, S_PX0, S_PX1, S_PX2, S_PX3, S_PX4
} st_t;
st_t st;

logic  [7:0] ny, y;
logic        fx, fy, cf, bank1, bank2;
logic  [2:0] c01, c0b;
logic  [5:0] sn;                        // sprite number
logic  [7:0] b0, b1, b2;
logic  [9:0] ssx;
logic        sflx;
logic  [3:0] srow;
logic  [7:0] scode;
logic  [2:0] scol;
logic  [7:0] sl0, sl1, sr0, sr1;
logic  [3:0] si;
logic  [4:0] g;                         // output group
logic  [2:0] k;                         // pixel in group
logic  [7:0] traw;
logic  [9:0] tcode;
logic  [7:0] ch0, ch1, bm0, bm1, bm2, bm3;
logic  [9:0] idx;
logic  [3:0] lo;

// sprite under test (b3 = spr_q in S_SP4)
wire  [9:0] sy_s  = fy ? {2'd0, b0} + 10'd1 : 10'd241 - {2'd0, b0};
wire  [9:0] srw   = {2'd0, y} - sy_s;
wire        s_hit = srw[9:4] == 6'd0;
wire  [3:0] s_r   = (b1[7] ^ fy) ? ~srw[3:0] : srw[3:0];
wire [13:0] s_ba  = {scode, srow[3], 1'b0, srow[2:0]};       // code * 32 + row offset (left half)

// sprite pixel si: screen x = ssx + si, local column flipped by the sprite's x flip
wire  [3:0] s_c   = sflx ? ~si : si;
wire  [7:0] s_p0  = s_c[3] ? sr0 : sl0;
wire  [7:0] s_p1  = s_c[3] ? sr1 : sl1;
wire  [1:0] s_pen = {s_p0[~s_c[2:0]], s_p1[~s_c[2:0]]};
wire  [9:0] s_x   = ssx + {6'd0, si};

// compose: output column ox = g * 8 + k, source column x
wire  [7:0] ox    = {g, k};
wire  [7:0] x     = cf ? ~ox : ox;
wire  [7:0] tx    = fx ? ~x : x;
wire  [7:0] ty    = fy ? ~y : y;
wire  [7:0] bx    = fx ? x : ~x;
wire  [7:0] brow  = fy ? y : ~y;
wire  [7:0] gx    = cf ? ~{g, 3'b000} : {g, 3'b000};       // a source column inside this group
wire  [4:0] tcol  = fx ? ~gx[7:3] : gx[7:3];
wire  [4:0] bcol  = fx ? gx[7:3] : ~gx[7:3];
wire  [1:0] t_pen = {ch0[~tx[2:0]], ch1[~tx[2:0]]};

// REF-APPROX-20261203 begin: text tile colour as the reference model guesses it ("not sure how to handle attributes
// about color"): every tile takes attribute byte 01, tile code 74 takes byte 0B (colour modulo 8); the other attribute
// bytes are stored but not decoded. Tile banks: gfxmode [5] adds C0 to codes C0-FF, gfxmode [7] sets code bit 9.
wire  [9:0] t_code = {bank2, 1'b0, tx_q} + ((bank1 && tx_q >= 8'hC0) ? 10'h0C0 : 10'h000);
wire  [2:0] t_col  = (traw == 8'h74) ? c0b : c01;
// REF-APPROX-20261203 end

wire  [5:0] base  = (sb_q[1:0] != 2'd0) ? {1'b0, sb_q[4:0]} : {1'b1, t_col, t_pen};

always_ff @(posedge clk) begin
    if (rst) begin
        st <= S_IDLE;
    end else begin
        case (st)
            S_IDLE: if (sol && (vcnt + 8'd1) >= 8'd16 && (vcnt + 8'd1) < 8'd240) begin
                ny    <= vcnt + 8'd1;
                y     <= crt_flip ? ~(vcnt + 8'd1) : vcnt + 8'd1;
                cf    <= crt_flip;
                fx    <= gfxmode[0];
                fy    <= gfxmode[1];
                bank1 <= gfxmode[5];
                bank2 <= gfxmode[7];
                st    <= S_AT0;
            end
            S_AT0: st <= S_AT1;
            S_AT1: begin
                c01 <= spr_q[2:0];
                st  <= S_AT2;
            end
            S_AT2: begin
                c0b <= spr_q[2:0];
                sn  <= 6'd0;
                st  <= S_SP0;
            end
            S_SP0: st <= S_SP1;
            S_SP1: begin
                b0 <= spr_q;
                st <= S_SP2;
            end
            S_SP2: begin
                b1 <= spr_q;
                st <= S_SP3;
            end
            S_SP3: begin
                b2 <= spr_q;
                st <= S_SP4;
            end
            S_SP4: begin
                ssx   <= fx ? 10'd240 - {2'd0, spr_q} : {2'd0, spr_q};
                sflx  <= b1[6] ^ fx;
                srow  <= s_r;
                scode <= {b2[4:3], b1[5:0]};
                scol  <= b2[2:0];
                if (s_hit) st <= S_SR0;
                else begin
                    sn <= sn + 6'd1;
                    st <= (sn == 6'd47) ? S_CG0 : S_SP0;
                    g  <= 5'd0;
                end
            end
            S_SR0: st <= S_SR1;
            S_SR1: begin
                sl0 <= vs0_d;
                sl1 <= vs1_d;
                st  <= S_SR2;
            end
            S_SR2: begin
                sr0 <= vs0_d;
                sr1 <= vs1_d;
                si  <= 4'd0;
                st  <= S_SW;
            end
            S_SW: begin
                si <= si + 4'd1;
                if (si == 4'd15) begin
                    sn <= sn + 6'd1;
                    st <= (sn == 6'd47) ? S_CG0 : S_SP0;
                    g  <= 5'd0;
                end
            end
            S_CG0: st <= S_CG1;
            S_CG1: begin
                traw  <= tx_q;
                tcode <= t_code;
                bm0   <= vram_q;
                st    <= S_CG2;
            end
            S_CG2: begin
                bm1 <= vram_q;
                st  <= S_CG3;
            end
            S_CG3: begin
                bm2 <= vram_q;
                ch0 <= vs0_d;
                ch1 <= vs1_d;
                st  <= S_CG4;
            end
            S_CG4: begin
                bm3 <= vram_q;
                k   <= 3'd0;
                st  <= S_PX0;
            end
            S_PX0: st <= S_PX1;
            S_PX1: begin
                idx <= {bm0[bx[2:0]], bm2[bx[2:0]], bm1[bx[2:0]], bm3[bx[2:0]], base};
                st  <= S_PX2;
            end
            S_PX2: st <= S_PX3;
            S_PX3: begin
                lo <= prom_d[3:0];
                st <= S_PX4;
            end
            S_PX4: begin
                k <= k + 3'd1;
                if (k == 3'd7) begin
                    g  <= g + 5'd1;
                    st <= (g == 5'd31) ? S_IDLE : S_CG0;
                end else begin
                    st <= S_PX0;
                end
            end
            default: st <= S_IDLE;
        endcase
    end
end

always_comb begin
    vram_a = 15'd0;
    tx_a   = {ty[7:3], tcol};
    spr_a  = 8'd0;
    sb_wa  = s_x[7:0];
    sb_wd  = {3'd0, scol, s_pen};
    sb_we  = 1'b0;
    sb_ra  = x;
    pb_wa  = {ny[0], ox};
    pb_wd  = {prom_d[3:0], lo};
    pb_we  = 1'b0;
    prom_a = {1'b0, idx};
    vs0_a  = {3'd0, s_ba};
    vs1_a  = {3'd0, s_ba} + 17'h02000;
    case (st)
        S_AT0:  spr_a = 8'h01;
        S_AT1:  spr_a = 8'h0B;
        S_SP0:  spr_a = {sn, 2'd0} + 8'h40;
        S_SP1:  spr_a = {sn, 2'd1} + 8'h40;
        S_SP2:  spr_a = {sn, 2'd2} + 8'h40;
        S_SP3:  spr_a = {sn, 2'd3} + 8'h40;
        S_SR1: begin
            vs0_a = {3'd0, s_ba} + 17'h00008;
            vs1_a = {3'd0, s_ba} + 17'h02008;
        end
        S_SW:   sb_we = s_x[9:8] == 2'd0 && s_pen != 2'd0;
        S_CG0:  vram_a = {2'd0, brow, bcol};
        S_CG1:  vram_a = {2'd1, brow, bcol};
        S_CG2: begin
            vram_a = {2'd2, brow, bcol};
            vs0_a  = 17'h04000 + {4'd0, tcode, ty[2:0]};
            vs1_a  = 17'h06000 + {4'd0, tcode, ty[2:0]};
        end
        S_CG3:  vram_a = {2'd3, brow, bcol};
        S_PX1: begin
            sb_wa = x;
            sb_wd = 8'd0;
            sb_we = 1'b1;
        end
        S_PX3:  prom_a = {1'b1, idx};
        S_PX4:  pb_we = 1'b1;
        default: ;
    endcase
end

// display: pixel line buffer at (vcnt, hcnt), read one pixel ahead; colour byte BB GGG RRR through the reference weights
logic       vis_d, hb_d, vb_d, hs_d, vs_d;
wire  [7:0] cb = pb_q;

always_ff @(posedge clk) begin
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
        video_r      <= vis_d ? (cb[0] ? 8'h21 : 8'h00) + (cb[1] ? 8'h47 : 8'h00) + (cb[2] ? 8'h97 : 8'h00) : 8'h00;
        video_g      <= vis_d ? (cb[3] ? 8'h21 : 8'h00) + (cb[4] ? 8'h47 : 8'h00) + (cb[5] ? 8'h97 : 8'h00) : 8'h00;
        video_b      <= vis_d ? (cb[6] ? 8'h52 : 8'h00) + (cb[7] ? 8'hAD : 8'h00) : 8'h00;
        video_hs     <= hs_d;
        video_vs     <= vs_d;
        video_hblank <= hb_d;
        video_vblank <= vb_d;
        vis_d        <= (hcnt < 9'd256) && (vcnt >= 8'd16) && (vcnt < 8'd240);
        hb_d         <= hcnt >= 9'd256;
        vb_d         <= (vcnt < 8'd16) || (vcnt >= 8'd240);
        hs_d         <= (hcnt >= hs_start) && (hcnt < hs_start + 9'd32);
        vs_d         <= ({1'b0, vcnt} >= vs_start) && ({1'b0, vcnt} < vs_start + 9'd3);
    end
end

wire unused_video = &{1'b0, ny[7:1], tcode & 10'd0};

endmodule
