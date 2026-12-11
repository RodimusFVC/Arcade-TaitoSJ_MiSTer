//============================================================================
//  retofinv_video - Return of the Invaders video: 36 x 28 bg tilemap (4 bpp, colour lookup PROM), 64 sprites (16 x 16,
//  4 bpp, 2 x 2 sizes, colour lookup PROM, pen FF transparent), 36 x 28 fg tilemap (1 bpp), 256-colour PROM palette
//  Copyright (C) 2026 Rodimus
//  Based on MAME retofinv.cpp (Jarek Parchanski, Andrea Mazzoleni, BSD-3-Clause)
//
//  Raster: 6.144 MHz pixel (pix_ce from the board), 384 x 264, visible x 0-287, lines 16-239 (screen lines 0-223).
//  Each visible line d is rendered during raster line d - 1 into one half of the pixel line buffer (palette index) and
//  shown on line d. A line is rendered in two passes:
//    sprites  the 64 sprites in drawing order into the sprite line buffer (colour lookup value; FF = none); a later
//             sprite overwrites an earlier one; clipped to x 16-271
//    tiles    per 8 pixels: fg code / colour, bg code / colour (tile map in the 36 x 28 layout), fg byte, bg bytes,
//             then per pixel: bg colour lookup, composed with the sprite entry (cleared after use) and the fg pixel
//  Colour lookup PROM (decoded on read): original sets = two 4-bit PROMs (high / low nibble, read through both video
//  store ports), address bits 2-0 reversed; bootleg sets = one 8-bit PROM, data bits 7-4 reversed.
//  Video ROM store layout: sprites 0000 (lower / upper half 0000 / 4000), bg tiles 8000 (A000), fg tiles C000, colour
//  lookup low nibble / bootleg PROM E000, high nibble E800. PROM block: palette red 000, green 100, blue 200.
//  Memories: vr = RAM block 1 port B (8000-A7FF, offset = address - 8000), sb = sprite line buffer (A write, B read),
//  lb = pixel line buffer (A write, B read); data one clock after the address.
//============================================================================

module retofinv_video
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pix_ce,

    input  logic        flip,               // B800 bit 0: tile maps turned, sprite flip bits inverted
    input  logic        fg_bank,            // B801 bit 0
    input  logic        bg_bank,            // B802 bit 0
    input  logic        boot_cl,            // bootleg colour lookup PROM
    input  logic        out_flip,           // CRT flip: picture turned 180 degrees
    input  logic  [3:0] h_adj,
    input  logic  [3:0] v_adj,

    output logic        vbl_start,          // one clock at the start of line 240

    output logic  [7:0] video_r,
    output logic  [7:0] video_g,
    output logic  [7:0] video_b,
    output logic        video_hs,
    output logic        video_vs,
    output logic        video_hblank,
    output logic        video_vblank,

    output logic [13:0] vr_a,
    input  logic  [7:0] vr_q,
    output logic  [8:0] sb_wa,
    output logic  [7:0] sb_wd,
    output logic        sb_we,
    output logic  [8:0] sb_ra,
    input  logic  [7:0] sb_q,
    output logic  [9:0] lb_wa,
    output logic  [7:0] lb_wd,
    output logic        lb_we,
    output logic  [9:0] lb_ra,
    input  logic  [7:0] lb_q,
    output logic [16:0] v0_a,
    input  logic  [7:0] v0_q,
    output logic [16:0] v1_a,
    input  logic  [7:0] v1_q,
    output logic  [9:0] prom_a,
    input  logic  [7:0] prom_d
);

localparam logic [16:0] SPR = 17'h00000, BGT = 17'h08000, FGT = 17'h0C000, CLO = 17'h0E000, CHI = 17'h0E800;

/////////////////////////////  Raster  /////////////////////////////

// RASTER-DERIVED-20261203 begin: 384 x 264 at 6.144 MHz (the reference model: 288 x 224 visible, 60.58 Hz, no blanking)
localparam logic [8:0] H_TOTAL = 9'd384, V_TOTAL = 9'd264, V_VIS0 = 9'd16, V_VIS1 = 9'd240;
// RASTER-DERIVED-20261203 end

logic [8:0] hcnt, vcnt;
logic       sol;

always_ff @(posedge clk) begin
    sol <= 1'b0;
    if (reset) begin
        hcnt <= 9'd0;
        vcnt <= 9'd0;
    end else if (pix_ce) begin
        if (hcnt == H_TOTAL - 9'd1) begin
            hcnt <= 9'd0;
            vcnt <= (vcnt == V_TOTAL - 9'd1) ? 9'd0 : vcnt + 9'd1;
            sol  <= 1'b1;
        end else begin
            hcnt <= hcnt + 9'd1;
        end
    end
end

assign vbl_start = sol && vcnt == V_VIS1;

/////////////////////////////  Line engine  /////////////////////////////

typedef enum logic [2:0] { E_IDLE, E_CLR, E_SRD, E_SEV, E_SGF, E_SWR, E_TAT, E_TPX } est_t;
est_t        est;
logic  [4:0] step;
logic  [5:0] k;                     // sprite
logic        xp;                    // sprite x part (16-pixel column)
logic  [5:0] grp;                   // tile group (8 screen pixels)
logic  [7:0] ln;                    // screen line 0-223 being rendered
logic        half;
logic  [7:0] s_code, s_col, s_y, s_x, s_a, s_xl;
logic  [8:0] clr_a;

// sprite evaluation (registers loaded in E_SRD)
wire        sizey = s_a[2];
wire        sizex = s_a[3];
// REF-APPROX-20261203 begin: sprite flip as the reference model's (its own note: not sure, hardly ever used): the flip
// screen bit inverts each sprite's flip x / y bits; sprite positions are not mirrored
wire        sfx   = s_a[0] ^ flip;
wire        sfy   = s_a[1] ^ flip;
// REF-APPROX-20261203 end
wire  [8:0] yv    = {s_y, s_a[7]};                                  // (y << 1) + bit 7
wire  [7:0] yt    = 8'd1 - yv[7:0] - {3'd0, sizey, 4'd0};           // (257 - v - 16 x sizey) & FF
wire  [9:0] rel   = {2'd0, ln} + 10'd32 - {2'd0, yt};              // line - ((yt) - 32)
wire        s_hit = !rel[9] && (sizey ? rel[8:5] == 4'd0 : rel[8:4] == 5'd0);
wire  [9:0] sx    = {1'b0, s_x, s_xl[7]} - 10'd39;                  // signed
logic  [3:0] srow;
logic  [7:0] scode;
logic  [9:0] sxb;
logic  [3:0][7:0] slo, shi;
logic  [5:0] scol;

wire        cy    = rel[4] ^ (sizey & sfy);
wire  [3:0] prow  = sfy ? ~rel[3:0] : rel[3:0];
wire        cx    = xp ^ (sizex & sfx);
wire  [7:0] code_n = {s_code[7:2], sizey ? cy : s_code[1], sizex ? cx : s_code[0]};

// sprite gfx fetch: step 0..3 issue column group step (lower half on v0, upper half on v1), data one clock later
wire [16:0] sg_lo = SPR + {2'd0, scode, srow[3], step[1:0], srow[2:0]};
wire [16:0] sg_hi = sg_lo + 17'h04000;

// sprite pixel: step i (0-15) issues the colour lookup of pixel i, step i + 1 writes it
wire  [3:0] spi   = step[3:0];
wire  [3:0] stc   = sfx ? ~spi : spi;
wire  [1:0] sxi   = stc[1:0];
wire  [7:0] slb   = slo[stc[3:2]];
wire  [7:0] shb   = shi[stc[3:2]];
wire  [3:0] spix  = {slb[3'd7 - {1'b0, sxi}], shb[3'd3 - {1'b0, sxi}], shb[3'd7 - {1'b0, sxi}], slb[3'd3 - {1'b0, sxi}]};
logic [9:0] swx, swx_q;
logic       swr_ok;

function automatic logic [10:0] cl_addr(input logic boot, input logic [10:0] i);
    cl_addr = boot ? i : {i[10:3], i[0], i[1], i[2]};
endfunction

wire  [7:0] cl_val = boot_cl ? {v0_q[4], v0_q[5], v0_q[6], v0_q[7], v0_q[3:0]} : {v1_q[3:0], v0_q[3:0]};

// tiles (logical coordinates: turned when flip)
wire  [5:0] tcol   = flip ? 6'd35 - grp : grp;
wire  [7:0] lnl    = flip ? 8'd223 - ln : ln;
wire  [4:0] trow   = lnl[7:3];
wire  [2:0] ty     = lnl[2:0];
wire  [5:0] tcm    = tcol - 6'd2;
wire  [4:0] trr    = trow + 5'd2;
wire  [9:0] tidx   = tcm[5] ? {tcm[4:0], trr} : {trr, tcm[4:0]};
logic  [7:0] fcode, fcol, bcode, bcol, fbyte;
logic  [7:0] blo_l, bhi_l, blo_r, bhi_r;

wire [16:0] bg_lo_l = BGT + {3'd0, bg_bank, bcode, 1'b0, ty};
wire [16:0] bg_lo_r = BGT + {3'd0, bg_bank, bcode, 1'b1, ty};
wire [16:0] fg_a    = FGT + {5'd0, fg_bank, fcode, ty};

// tile pixel p (0-7, screen order): logical pixel within the tile
wire  [2:0] tpx    = step[2:0];
wire  [2:0] lpx    = flip ? ~tpx : tpx;
wire  [1:0] bxi    = lpx[1:0];
wire  [7:0] bl     = lpx[2] ? blo_r : blo_l;
wire  [7:0] bh     = lpx[2] ? bhi_r : bhi_l;
wire  [3:0] bpix   = {bl[3'd7 - {1'b0, bxi}], bh[3'd3 - {1'b0, bxi}], bh[3'd7 - {1'b0, bxi}], bl[3'd3 - {1'b0, bxi}]};
logic        f_on, f_on_q;
logic  [8:0] cxq;

wire [8:0] dl  = vcnt + 9'd1;                                       // line shown next
wire       go  = sol && dl >= V_VIS0 && dl < V_VIS1;
wire [7:0] dsl = dl[7:0] - V_VIS0[7:0];                             // its screen line

always_comb begin
    vr_a  = 14'd0;
    v0_a  = 17'd0;
    v1_a  = 17'd0;
    sb_ra = {grp, tpx};
    case (est)
        E_SRD: case (step[2:0])
            3'd0: vr_a = 14'h0F80 + {7'd0, k, 1'b0};
            3'd1: vr_a = 14'h0F81 + {7'd0, k, 1'b0};
            3'd2: vr_a = 14'h1780 + {7'd0, k, 1'b0};
            3'd3: vr_a = 14'h1781 + {7'd0, k, 1'b0};
            3'd4: vr_a = 14'h1F80 + {7'd0, k, 1'b0};
            default: vr_a = 14'h1F81 + {7'd0, k, 1'b0};
        endcase
        E_SGF: begin
            v0_a = sg_lo;
            v1_a = sg_hi;
        end
        E_SWR: begin
            v0_a = CLO + {6'd0, cl_addr(boot_cl, {1'b0, scol, spix})};
            v1_a = CHI + {6'd0, cl_addr(boot_cl, {1'b0, scol, spix})};
        end
        E_TAT: begin
            case (step[2:0])
                3'd0: vr_a = {4'h0, tidx};
                3'd1: vr_a = {4'h1, tidx};
                3'd2: vr_a = {4'h8, tidx};
                default: vr_a = {4'h9, tidx};
            endcase
            if (step[2:0] == 3'd3) v0_a = fg_a;
            if (step[2:0] == 3'd4) begin
                v0_a = bg_lo_l;
                v1_a = bg_lo_l + 17'h02000;
            end
            if (step[2:0] == 3'd5) begin
                v0_a = bg_lo_r;
                v1_a = bg_lo_r + 17'h02000;
            end
        end
        E_TPX: begin
            v0_a = CLO + {6'd0, cl_addr(boot_cl, {1'b1, bcol[5:0], bpix})};
            v1_a = CHI + {6'd0, cl_addr(boot_cl, {1'b1, bcol[5:0], bpix})};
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
        clr_a <= 9'd0;
    end else begin
        case (est)
            E_IDLE: begin
                if (go) begin
                    est  <= E_SRD;
                    step <= 5'd0;
                    k    <= 6'd0;
                    ln   <= out_flip ? 8'd223 - dsl : dsl;
                    half <= dl[0];
                end
            end
            E_CLR: begin
                sb_wa <= clr_a;
                sb_wd <= 8'hFF;
                sb_we <= 1'b1;
                clr_a <= clr_a + 9'd1;
                if (clr_a == 9'd511) est <= E_IDLE;
            end
            E_SRD: begin
                case (step[2:0])
                    3'd1: s_code <= vr_q;
                    3'd2: s_col  <= vr_q;
                    3'd3: s_y    <= vr_q;
                    3'd4: s_x    <= vr_q;
                    3'd5: s_a    <= vr_q;
                    3'd6: s_xl   <= vr_q;
                    default: ;
                endcase
                step <= step + 5'd1;
                if (step[2:0] == 3'd6) begin
                    est  <= E_SEV;
                    step <= 5'd0;
                    xp   <= 1'b0;
                end
            end
            E_SEV: begin
                srow  <= prow;
                scode <= code_n;
                sxb   <= sx + {5'd0, xp, 4'd0};
                scol  <= s_col[5:0];
                step  <= 5'd0;
                if (s_hit) est <= E_SGF;
                else if (k == 6'd63) begin
                    est <= E_TAT;
                    grp <= 6'd0;
                end else begin
                    est <= E_SRD;
                    k   <= k + 6'd1;
                end
            end
            E_SGF: begin
                if (step != 5'd0) begin
                    slo[step[1:0] - 2'd1] <= v0_q;
                    shi[step[1:0] - 2'd1] <= v1_q;
                end
                step <= step + 5'd1;
                if (step[2:0] == 3'd4) begin
                    est  <= E_SWR;
                    step <= 5'd0;
                end
            end
            E_SWR: begin
                // step i issues pixel i's lookup (i < 16); step i + 1 writes it
                swx    <= sxb + {6'd0, step[3:0]};
                swr_ok <= step[4] == 1'b0;
                swx_q  <= swx;
                if (step != 5'd0) begin
                    sb_wa <= swx[8:0];
                    sb_wd <= cl_val;
                    sb_we <= cl_val != 8'hFF && !swx[9] && swx >= 10'd16 && swx <= 10'd271;
                end
                step <= step + 5'd1;
                if (step == 5'd16) begin
                    step <= 5'd0;
                    if (sizex && !xp) begin
                        xp  <= 1'b1;
                        est <= E_SEV;
                    end else if (k == 6'd63) begin
                        est <= E_TAT;
                        grp <= 6'd0;
                    end else begin
                        est <= E_SRD;
                        k   <= k + 6'd1;
                    end
                end
            end
            E_TAT: begin
                case (step[2:0])
                    3'd1: fcode <= vr_q;
                    3'd2: fcol  <= vr_q;
                    3'd3: bcode <= vr_q;
                    3'd4: begin
                        bcol  <= vr_q;
                        fbyte <= v0_q;
                    end
                    3'd5: begin
                        blo_l <= v0_q;
                        bhi_l <= v1_q;
                    end
                    3'd6: begin
                        blo_r <= v0_q;
                        bhi_r <= v1_q;
                    end
                    default: ;
                endcase
                step <= step + 5'd1;
                if (step[2:0] == 3'd6) begin
                    est  <= E_TPX;
                    step <= 5'd0;
                end
            end
            E_TPX: begin
                // step p (0-7) issues pixel p's bg lookup and sprite read; step p + 1 composes and writes it
                f_on   <= fbyte[lpx] && fcol != 8'd0;
                cxq    <= {grp, tpx};
                f_on_q <= f_on;
                if (step != 5'd0) begin
                    lb_wa <= {half, cxq};
                    lb_wd <= f_on ? fcol : (sb_q != 8'hFF) ? sb_q : cl_val;
                    lb_we <= 1'b1;
                    sb_wa <= cxq;
                    sb_wd <= 8'hFF;
                    sb_we <= 1'b1;
                end
                step <= step + 5'd1;
                if (step == 5'd8) begin
                    step <= 5'd0;
                    if (grp == 6'd35) est <= E_IDLE;
                    else begin
                        grp <= grp + 6'd1;
                        est <= E_TAT;
                    end
                end
            end
            default: est <= E_IDLE;
        endcase
    end
end

/////////////////////////////  Output: pixel line buffer -> palette PROM  /////////////////////////////

logic  [2:0] ph;
logic  [7:0] pen_o;
logic  [3:0] cr, cg, cb;
logic        vis_d, hs_d, vs_d, hb_d, vb_d;
logic  [8:0] hs_start, vs_start;

assign hs_start = 9'd320 + {{5{h_adj[3]}}, h_adj};
assign vs_start = 9'd248 + {{5{v_adj[3]}}, v_adj};

wire [8:0] hx = out_flip ? 9'd287 - hcnt : hcnt;

always_ff @(posedge clk) begin
    if (pix_ce) begin
        lb_ra <= {vcnt[0], hx};
        ph    <= 3'd0;
    end else if (ph != 3'd7) begin
        ph <= ph + 3'd1;
    end
    if (ph == 3'd1) pen_o <= lb_q;
    if (ph == 3'd2) cr    <= prom_d[3:0];
    if (ph == 3'd3) cg    <= prom_d[3:0];
    if (ph == 3'd4) cb    <= prom_d[3:0];
end

assign prom_a = (ph == 3'd1) ? {2'b00, lb_q} : (ph == 3'd2) ? {2'b01, pen_o} : {2'b10, pen_o};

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
        video_r      <= vis_d ? {cr, cr} : 8'd0;
        video_g      <= vis_d ? {cg, cg} : 8'd0;
        video_b      <= vis_d ? {cb, cb} : 8'd0;
        video_hs     <= hs_d;
        video_vs     <= vs_d;
        video_hblank <= hb_d;
        video_vblank <= vb_d;
        vis_d        <= (hcnt < 9'd288) && (vcnt >= V_VIS0) && (vcnt < V_VIS1);
        hs_d         <= (hcnt >= hs_start) && (hcnt < hs_start + 9'd32);
        vs_d         <= (vcnt >= vs_start) && (vcnt < vs_start + 9'd3);
        hb_d         <= (hcnt >= 9'd288);
        vb_d         <= (vcnt < V_VIS0) || (vcnt >= V_VIS1);
    end
end

wire unused_video = &{1'b0, s_col[7:6], fcol & 8'd0, bcol[7:6], swr_ok, swx_q, f_on_q, sb_q & 8'd0};

endmodule
