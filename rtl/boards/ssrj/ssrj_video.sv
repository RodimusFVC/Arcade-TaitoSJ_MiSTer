//============================================================================
//  ssrj_video - Super Speed Race Junior video: four 32 x 32 tilemaps of 8 x 8 3 bpp tiles (column scan, two bytes a
//  tile: code 9-0, colour 13-12, flip x 14, flip y 15) in video RAM C000-DFFF, palette of 16 x 8 colours.
//  Copyright (C) 2026 Rodimus
//  Based on MAME ssrj.cpp (Tomasz Slanina, BSD-3-Clause)
//
//  Frame: 256 lines, visible x 0-271, lines 8-247. Layers back to front: tilemap 0 (C000, scroll x = FF - E802,
//  scroll y = E800, opaque, colours 0-3), objects (6 strips of 5 x 32 tiles from D000, colours 8-11), tilemap 1 (C800,
//  colours 4-7), tilemap 3 (D800, colours 12-15); pen 0 transparent above tilemap 0. Objects take their y / x / enable
//  bytes (E880 + 20 i, + 2, + 3) from the copy of scroll RAM made at vblank start (block 2), the rest is read live.
//  Line engine: output line ny is rendered during line ny - 1 (source row y = ny, CRT flip: 255 - ny; source column x
//  = ox, CRT flip: 271 - ox): tilemap 0's row into the row buffer (block 8, by tilemap x), objects into the object
//  line buffer (block 7), then 34 groups of 8 pixels composed into the pixel line buffer (block 6, two lines of 512,
//  palette index), shown during line ny.
//  Pools: video ROM store vs0 = planes 0 (0000) / 2 (2000), vs1 = plane 1 (4000); RAM blocks 1, 2, 5 (scroll RAM, port
//  B), 6, 7, 8.
//============================================================================

module ssrj_video
(
    input  logic        clk,
    input  logic        rst,
    input  logic        pix_ce,
    input  logic        sol,
    input  logic  [8:0] hcnt,
    input  logic  [7:0] vcnt,
    input  logic        crt_flip,
    input  logic  [8:0] hs_start,
    input  logic  [8:0] vs_start,

    output logic [12:0] vram_a,
    input  logic  [7:0] vram_q,
    output logic [10:0] scr_a,
    input  logic  [7:0] scr_q,
    output logic  [7:0] ob_wa,              // scroll RAM copy (block 2)
    output logic  [7:0] ob_wd,
    output logic        ob_we,
    output logic  [7:0] ob_ra,
    input  logic  [7:0] ob_q,
    output logic  [7:0] t0_wa,              // tilemap 0 row buffer (block 8)
    output logic  [7:0] t0_wd,
    output logic        t0_we,
    output logic  [7:0] t0_ra,
    input  logic  [7:0] t0_q,
    output logic  [8:0] ol_wa,              // object line buffer (block 7)
    output logic  [7:0] ol_wd,
    output logic        ol_we,
    output logic  [8:0] ol_ra,
    input  logic  [7:0] ol_q,
    output logic  [9:0] pb_wa,              // pixel line buffer (block 6)
    output logic  [7:0] pb_wd,
    output logic        pb_we,
    output logic  [9:0] pb_ra,
    input  logic  [7:0] pb_q,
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

typedef enum logic [5:0] {
    S_IDLE, S_CP0, S_CP1, S_L0, S_L1, S_L2, S_L3,
    S_T0, S_T1, S_T2, S_T3, S_T4, S_T5, S_TW,
    S_O0, S_O1, S_O2, S_O3, S_K0, S_K1, S_K2, S_K3, S_K4, S_K5, S_KW,
    S_G0, S_G1, S_G2, S_G3, S_G4, S_G5, S_G6, S_G7, S_P0, S_P1
} st_t;
st_t st;

logic  [7:0] ny, y, scy, scx, hack;
logic        cf;
logic  [7:0] cpi;                       // copy index
logic  [4:0] tc;                        // tilemap 0 column
logic  [7:0] lo, hi;                    // tile entry (tilemap 0 / object tile)
logic  [7:0] p0, p1, p2;                // its planes (MSB, middle, LSB)
logic  [2:0] pi;                        // pixel in tile
logic  [2:0] oi, ok;                    // object, column
logic  [7:0] oy, ox0;
logic  [2:0] orow;
logic  [4:0] oj;
logic  [8:0] opx;
logic  [5:0] g;                         // output group 0-33
logic  [2:0] k;                         // pixel in group
logic  [7:0] l1, h1, l3, h3, q0, q1, q2, w0, w1, w2;

// object strip: tile j's top (247 - (oy + 8 j)) & FF covers line y without wrapping
wire  [7:0] od   = 8'd247 - oy - y;
wire  [2:0] or_r = 3'd0 - od[2:0];
wire  [7:0] oj8  = od + {5'd0, or_r};
wire        ohit = y >= {5'd0, or_r};

// tile pixel from its planes, column with flip x
function automatic [2:0] tpix(input [7:0] a, input [7:0] b, input [7:0] c, input [2:0] col, input fl);
    reg [2:0] cc;
    begin
        cc   = fl ? col : ~col;
        tpix = {a[cc], b[cc], c[cc]};
    end
endfunction

// compose: output column ox = g * 8 + k, source column x
wire  [8:0] oxo  = {g, k};
wire  [8:0] x    = cf ? 9'd271 - oxo : oxo;
wire  [8:0] gx   = cf ? 9'd271 - {g, 3'b000} : {g, 3'b000};
wire  [7:0] t0x  = x[7:0] + 8'hFF - scx;
wire  [7:0] ty0  = y + scy;
wire  [7:0] nyv  = vcnt + 8'd1;
wire        lin  = nyv >= 8'd8 && nyv < 8'd248;

always_ff @(posedge clk) begin
    if (rst) begin
        st <= S_IDLE;
    end else begin
        case (st)
            S_IDLE: begin
                if (sol && vcnt == 8'd248) begin
                    cpi <= 8'h80;
                    st  <= S_CP0;
                end else if (sol && lin) begin
                    ny <= nyv;
                    y  <= crt_flip ? ~nyv : nyv;
                    cf <= crt_flip;
                    st <= S_L0;
                end
            end
            S_CP0: st <= S_CP1;
            S_CP1: begin
                cpi <= cpi + 8'd1;
                st  <= (cpi == 8'hE7) ? S_IDLE : S_CP0;
            end
            S_L0: st <= S_L1;
            S_L1: begin
                scy <= scr_q;
                st  <= S_L2;
            end
            S_L2: begin
                scx <= scr_q;
                st  <= S_L3;
            end
            S_L3: begin
                hack <= scr_q;
                tc   <= 5'd0;
                st   <= S_T0;
            end
            S_T0: st <= S_T1;
            S_T1: begin
                lo <= vram_q;
                st <= S_T2;
            end
            S_T2: begin
                hi <= vram_q;
                st <= S_T3;
            end
            S_T3: st <= S_T4;
            S_T4: begin
                p0 <= vs0_d;
                p1 <= vs1_d;
                st <= S_T5;
            end
            S_T5: begin
                p2 <= vs0_d;
                pi <= 3'd0;
                st <= S_TW;
            end
            S_TW: begin
                pi <= pi + 3'd1;
                if (pi == 3'd7) begin
                    tc <= tc + 5'd1;
                    if (tc == 5'd31) begin
                        oi <= 3'd0;
                        st <= S_O0;
                    end else st <= S_T0;
                end
            end
            S_O0: st <= S_O1;
            S_O1: begin
                oy <= ob_q;
                st <= S_O2;
            end
            S_O2: begin
                ox0 <= ob_q;
                st  <= S_O3;
            end
            S_O3: begin
                ok   <= 3'd0;
                orow <= or_r;
                oj   <= oj8[7:3];
                if (ob_q == 8'd0 && ohit) st <= S_K0;
                else if (oi == 3'd5) begin
                    g  <= 6'd0;
                    st <= S_G0;
                end else begin
                    oi <= oi + 3'd1;
                    st <= S_O0;
                end
            end
            S_K0: st <= S_K1;
            S_K1: begin
                lo <= vram_q;
                st <= S_K2;
            end
            S_K2: begin
                hi <= vram_q;
                st <= S_K3;
            end
            S_K3: st <= S_K4;
            S_K4: begin
                p0 <= vs0_d;
                p1 <= vs1_d;
                st <= S_K5;
            end
            S_K5: begin
                p2  <= vs0_d;
                pi  <= 3'd0;
                opx <= {1'b0, ox0} + {3'd0, ok, 3'd0};
                st  <= S_KW;
            end
            S_KW: begin
                pi <= pi + 3'd1;
                if (pi == 3'd7) begin
                    ok <= ok + 3'd1;
                    if (ok != 3'd4) st <= S_K0;
                    else if (oi == 3'd5) begin
                        g  <= 6'd0;
                        st <= S_G0;
                    end else begin
                        oi <= oi + 3'd1;
                        st <= S_O0;
                    end
                end
            end
            S_G0: st <= S_G1;
            S_G1: begin
                l1 <= vram_q;
                st <= S_G2;
            end
            S_G2: begin
                h1 <= vram_q;
                st <= S_G3;
            end
            S_G3: begin
                l3 <= vram_q;
                st <= S_G4;
            end
            S_G4: begin
                h3 <= vram_q;
                q0 <= vs0_d;
                q1 <= vs1_d;
                st <= S_G5;
            end
            S_G5: begin
                q2 <= vs0_d;
                st <= S_G6;
            end
            S_G6: begin
                w0 <= vs0_d;
                w1 <= vs1_d;
                st <= S_G7;
            end
            S_G7: begin
                w2 <= vs0_d;
                k  <= 3'd0;
                st <= S_P0;
            end
            S_P0: st <= S_P1;
            S_P1: begin
                k <= k + 3'd1;
                if (k == 3'd7) begin
                    g  <= g + 6'd1;
                    st <= (g == 6'd33) ? S_IDLE : S_G0;
                end else st <= S_P0;
            end
            default: st <= S_IDLE;
        endcase
    end
end

// tile entry addresses: (column * 32 + row) * 2 (+ 1 = high byte) in map C000 / C800 / D000 (objects) / D800
wire  [4:0] g_col = gx[7:3];
wire [12:0] tm1_a = {2'b01, g_col, y[7:3], 1'b0};
wire [12:0] tm3_a = {2'b11, g_col, y[7:3], 1'b0};
wire  [4:0] oik   = {2'd0, oi} * 5'd5 + {2'd0, ok};                                  // i * 5 + k
wire [12:0] ob_ea = {2'b10, oik, ~oj, 1'b0};                                          // D000 + (i*5+k)*64 + (31-j)*2
wire  [7:0] ob_ya = {3'd0, oi, 2'b00} * 8'd5 + 8'h80;                                 // 80 + 20 i

// tile ROM rows (code * 8 + row): plane 0 at 0000 and plane 2 at 2000 (port 0), plane 1 at 4000 (port 1)
wire  [2:0] row0  = hi[7] ? ~ty0[2:0] : ty0[2:0];
wire  [2:0] rowk  = hi[7] ? ~orow : orow;
wire  [2:0] row1  = h1[7] ? ~y[2:0] : y[2:0];
wire  [2:0] row3  = h3[7] ? ~y[2:0] : y[2:0];
wire [12:0] ra_0  = {hi[1:0], lo, row0};
wire [12:0] ra_k  = {hi[1:0], lo, rowk};
wire [12:0] ra_1  = {h1[1:0], l1, row1};
wire [12:0] ra_3  = {h3[1:0], l3, row3};

wire  [2:0] tw_pen = tpix(p0, p1, p2, pi, hi[6]);
wire  [8:0] ow_x   = opx + {6'd0, pi};
wire  [2:0] pen1   = tpix(q0, q1, q2, x[2:0], h1[6]);
wire  [2:0] pen3   = tpix(w0, w1, w2, x[2:0], h3[6]);

// final palette index, back to front
wire  [6:0] pix_t0 = {2'b00, t0_q[4:0]};
wire  [6:0] pix_ob = (ol_q[2:0] != 3'd0) ? {2'b10, ol_q[4:0]} : pix_t0;
wire  [6:0] pix_1  = (pen1 != 3'd0) ? {2'b01, h1[5:4], pen1} : pix_ob;
// REF-APPROX-20261203 begin: tilemap 3 is drawn only while scroll RAM byte 101 holds 0B (the reference model's own
// "hack to display 4th tilemap"; the real enable is unknown)
wire  [6:0] pix_3  = (hack == 8'h0B && pen3 != 3'd0) ? {2'b11, h3[5:4], pen3} : pix_1;
// REF-APPROX-20261203 end

function automatic [16:0] rom_a(input [12:0] ra, input [1:0] plane);    // plane 0 / 1 / 2 -> 0000 / 4000 / 2000
    rom_a = {2'd0, plane == 2'd1, plane == 2'd2, ra};
endfunction

always_comb begin
    vram_a = 13'd0;
    scr_a  = 11'd0;
    ob_wa  = cpi;
    ob_wd  = scr_q;
    ob_we  = 1'b0;
    ob_ra  = ob_ya;
    t0_wa  = {tc, pi};
    t0_wd  = {3'd0, hi[5:4], tw_pen};
    t0_we  = 1'b0;
    t0_ra  = t0x;
    ol_wa  = ow_x;
    ol_wd  = {3'd0, hi[5:4], tw_pen};
    ol_we  = 1'b0;
    ol_ra  = x;
    pb_wa  = {ny[0], oxo};
    pb_wd  = {1'b0, pix_3};
    pb_we  = 1'b0;
    vs0_a  = rom_a(ra_0, 2'd0);
    vs1_a  = rom_a(ra_0, 2'd1);
    case (st)
        S_CP0:  scr_a = {3'd0, cpi};
        S_CP1:  ob_we = 1'b1;
        S_L0:   scr_a = 11'h000;
        S_L1:   scr_a = 11'h002;
        S_L2:   scr_a = 11'h101;
        S_T0:   vram_a = {2'b00, tc, ty0[7:3], 1'b0};
        S_T1:   vram_a = {2'b00, tc, ty0[7:3], 1'b1};
        S_T3: begin
            vs0_a = rom_a(ra_0, 2'd0);
            vs1_a = rom_a(ra_0, 2'd1);
        end
        S_T4:   vs0_a = rom_a(ra_0, 2'd2);
        S_TW:   t0_we = 1'b1;
        S_O0:   ob_ra = ob_ya;
        S_O1:   ob_ra = ob_ya + 8'd2;
        S_O2:   ob_ra = ob_ya + 8'd3;
        S_K0:   vram_a = ob_ea;
        S_K1:   vram_a = ob_ea + 13'd1;
        S_K3: begin
            vs0_a = rom_a(ra_k, 2'd0);
            vs1_a = rom_a(ra_k, 2'd1);
        end
        S_K4:   vs0_a = rom_a(ra_k, 2'd2);
        S_KW:   ol_we = ow_x < 9'd272 && tw_pen != 3'd0;
        S_G0:   vram_a = tm1_a;
        S_G1:   vram_a = tm1_a + 13'd1;
        S_G2:   vram_a = tm3_a;
        S_G3: begin
            vram_a = tm3_a + 13'd1;
            vs0_a  = rom_a(ra_1, 2'd0);
            vs1_a  = rom_a(ra_1, 2'd1);
        end
        S_G4:   vs0_a = rom_a(ra_1, 2'd2);
        S_G5: begin
            vs0_a = rom_a(ra_3, 2'd0);
            vs1_a = rom_a(ra_3, 2'd1);
        end
        S_G6:   vs0_a = rom_a(ra_3, 2'd2);
        S_P1: begin
            ol_wa = x;
            ol_wd = 8'd0;
            ol_we = 1'b1;
            pb_we = 1'b1;
        end
        default: ;
    endcase
end

// display: pixel line buffer, read one pixel ahead; palette = the reference model's hand-made colours
// REF-APPROX-20261203 begin: the colour PROM is not dumped; the palette is the reference model's hand-made table of 16 x 8
// colours (its own note: "nowhere near as accurate"), constant data read here at display time
function automatic [23:0] pal(input [6:0] i);
    case (i)
        7'd0: pal = 24'h000000;
        7'd1: pal = 24'h2A578C;
        7'd2: pal = 24'h000000;
        7'd3: pal = 24'h214BA0;
        7'd4: pal = 24'hFFFFFF;
        7'd5: pal = 24'h253851;
        7'd6: pal = 24'h1F1F2F;
        7'd7: pal = 24'h377BBE;
        7'd8: pal = 24'h000000;
        7'd9: pal = 24'h006329;
        7'd10: pal = 24'h0000FF;
        7'd11: pal = 24'h00FF00;
        7'd12: pal = 24'hFFFFFF;
        7'd13: pal = 24'hFF0000;
        7'd14: pal = 24'h002D69;
        7'd15: pal = 24'hFFFF00;
        7'd16: pal = 24'h000000;
        7'd17: pal = 24'h002000;
        7'd18: pal = 24'h004000;
        7'd19: pal = 24'h006000;
        7'd20: pal = 24'h008000;
        7'd21: pal = 24'h00A000;
        7'd22: pal = 24'h00C000;
        7'd23: pal = 24'h00F000;
        7'd24: pal = 24'h000000;
        7'd25: pal = 24'h200020;
        7'd26: pal = 24'h400040;
        7'd27: pal = 24'h600060;
        7'd28: pal = 24'h800080;
        7'd29: pal = 24'hA000A0;
        7'd30: pal = 24'hC000C0;
        7'd31: pal = 24'hF000F0;
        7'd32: pal = 24'h000000;
        7'd33: pal = 24'hFF0000;
        7'd34: pal = 24'h7F0000;
        7'd35: pal = 24'h000000;
        7'd36: pal = 24'h000000;
        7'd37: pal = 24'hAF0000;
        7'd38: pal = 24'hFFFFFF;
        7'd39: pal = 24'hFF7F7F;
        7'd40: pal = 24'h000000;
        7'd41: pal = 24'h202020;
        7'd42: pal = 24'h404040;
        7'd43: pal = 24'h606060;
        7'd44: pal = 24'h808080;
        7'd45: pal = 24'hA0A0A0;
        7'd46: pal = 24'hC0C0C0;
        7'd47: pal = 24'hF0F0F0;
        7'd48: pal = 24'h000000;
        7'd49: pal = 24'h202020;
        7'd50: pal = 24'h404040;
        7'd51: pal = 24'h606060;
        7'd52: pal = 24'h808080;
        7'd53: pal = 24'hA0A0A0;
        7'd54: pal = 24'hC0C0C0;
        7'd55: pal = 24'hF0F0F0;
        7'd56: pal = 24'h000000;
        7'd57: pal = 24'hFF0000;
        7'd58: pal = 24'h00009F;
        7'd59: pal = 24'h606060;
        7'd60: pal = 24'h000000;
        7'd61: pal = 24'hFFFF00;
        7'd62: pal = 24'h00FF00;
        7'd63: pal = 24'hFFFFFF;
        7'd64: pal = 24'h000000;
        7'd65: pal = 24'h0000FF;
        7'd66: pal = 24'h00007F;
        7'd67: pal = 24'h000000;
        7'd68: pal = 24'h000000;
        7'd69: pal = 24'h0000AF;
        7'd70: pal = 24'hFFFFFF;
        7'd71: pal = 24'h7F7FFF;
        7'd72: pal = 24'h000000;
        7'd73: pal = 24'hFFFF00;
        7'd74: pal = 24'h7F7F00;
        7'd75: pal = 24'h000000;
        7'd76: pal = 24'h000000;
        7'd77: pal = 24'hAFAF00;
        7'd78: pal = 24'hFFFFFF;
        7'd79: pal = 24'hFFFF7F;
        7'd80: pal = 24'h000000;
        7'd81: pal = 24'h00FF00;
        7'd82: pal = 24'h007F00;
        7'd83: pal = 24'h000000;
        7'd84: pal = 24'h000000;
        7'd85: pal = 24'h00AF00;
        7'd86: pal = 24'hFFFFFF;
        7'd87: pal = 24'h7FFF7F;
        7'd88: pal = 24'h000000;
        7'd89: pal = 24'h202020;
        7'd90: pal = 24'h404040;
        7'd91: pal = 24'h606060;
        7'd92: pal = 24'h808080;
        7'd93: pal = 24'hA0A0A0;
        7'd94: pal = 24'hC0C0C0;
        7'd95: pal = 24'hF0F0F0;
        7'd96: pal = 24'h000000;
        7'd97: pal = 24'h202020;
        7'd98: pal = 24'h404040;
        7'd99: pal = 24'h606060;
        7'd100: pal = 24'h808080;
        7'd101: pal = 24'hA0A0A0;
        7'd102: pal = 24'hC0C0C0;
        7'd103: pal = 24'hF0F0F0;
        7'd104: pal = 24'h000000;
        7'd105: pal = 24'h202020;
        7'd106: pal = 24'h404040;
        7'd107: pal = 24'h606060;
        7'd108: pal = 24'h808080;
        7'd109: pal = 24'hA0A0A0;
        7'd110: pal = 24'hC0C0C0;
        7'd111: pal = 24'hF0F0F0;
        7'd112: pal = 24'h000000;
        7'd113: pal = 24'h202020;
        7'd114: pal = 24'h404040;
        7'd115: pal = 24'h606060;
        7'd116: pal = 24'h808080;
        7'd117: pal = 24'hA0A0A0;
        7'd118: pal = 24'hC0C0C0;
        7'd119: pal = 24'hF0F0F0;
        7'd120: pal = 24'h000000;
        7'd121: pal = 24'hFFAFAF;
        7'd122: pal = 24'h0000FF;
        7'd123: pal = 24'hFFFFFF;
        7'd124: pal = 24'h000000;
        7'd125: pal = 24'hFF5050;
        7'd126: pal = 24'hFFFF00;
        7'd127: pal = 24'h00FF00;
        default: pal = 24'h000000;
    endcase
endfunction
// REF-APPROX-20261203 end

logic        vis_d, hb_d, vb_d, hs_d, vs_d;
wire  [23:0] rgb = pal(pb_q[6:0]);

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
        pb_ra        <= 10'd0;
    end else if (pix_ce) begin
        pb_ra        <= {vcnt[0], hcnt};
        video_r      <= vis_d ? rgb[23:16] : 8'h00;
        video_g      <= vis_d ? rgb[15:8] : 8'h00;
        video_b      <= vis_d ? rgb[7:0] : 8'h00;
        video_hs     <= hs_d;
        video_vs     <= vs_d;
        video_hblank <= hb_d;
        video_vblank <= vb_d;
        vis_d        <= (hcnt < 9'd272) && (vcnt >= 8'd8) && (vcnt < 8'd248);
        hb_d         <= hcnt >= 9'd272;
        vb_d         <= (vcnt < 8'd8) || (vcnt >= 8'd248);
        hs_d         <= (hcnt >= hs_start) && (hcnt < hs_start + 9'd32);
        vs_d         <= ({1'b0, vcnt} >= vs_start) && ({1'b0, vcnt} < vs_start + 9'd3);
    end
end

wire unused_video = &{1'b0, ny[7:1], pb_q[7], t0_q[7:5], ol_q[7:5], gx[8], gx[2:0]};

endmodule
