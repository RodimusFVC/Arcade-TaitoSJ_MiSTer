//============================================================================
//  taitosj_video_line.sv - Taito SJ video: renders one line of the 256 x 256 plane into the pixel line buffer
//  Copyright (C) 2026 Rodimus
//  Based on MAME taitosj_v.cpp (Nicola Salmoria, BSD-3-Clause)
//
//  One call (go) renders plane line vline, with the video registers sampled on go:
//    1. priority: the draw order for video_pri, four reads of the priority PROM (A0-A3 = mask of planes already
//       placed, A4-A7 = pri 3-0, pri 4 picks D2-D3 over D0-D1); Kick Start: the two line scroll bytes.
//    2. sprites, lowest priority first (1E, 1D .. 18, 0F .. 00, 1F): sprite RAM, then
//       - display row (with HINV / VINV) drawn into the sprite line buffer: bits 2-0 pen, bit 3 colour bit,
//         drawn inside the sprite clip (x 3-254, HINV x 1-252, lines 16-239) and again 256 pixels to the left;
//         bit 7 = some sprite is opaque here, unclipped and not wrapped (sprite / playfield collision);
//       - raw row (sprite RAM position and flips only) handed to the sprite / sprite checker.
//    3. compose: per 8-pixel group one new character column per playfield (column scroll byte, tile code, three
//       pattern bytes), then 8 pixels: playfields + sprite line buffer -> first opaque plane in draw order, else
//       the background pen; written to the pixel line buffer, sprite line buffer cleared behind it; sprite pixel
//       (bit 7) over an enabled opaque playfield k raises sl_hit[k].
//  Character RAM / tilemap block offsets (address - 9000): characters 0000-2FFF (bank 1 at 1800, planes 1000 / 0800 /
//  0000 = pen bits 2 / 1 / 0, leftmost pixel = bit 0), playfield k tilemap 3400 + 400 k.
//  All RAM / PROM reads: address in one clock, data the next. Worst case per line: 1704 clocks (go 1, priority 8,
//  24 sprites x 38, 33 column fetches x 15, 32 groups x 9), 684 character RAM reads (24 x 6 display rows,
//  24 x 6 raw rows, 33 x 12 playfield bytes).
//============================================================================

module taitosj_video_line
(
    input  logic             clk,
    input  logic             reset,

    input  logic             go,          // start line vline (one clock, ignored while busy)
    input  logic       [7:0] vline,       // plane line 0-255
    input  logic             vdisp,       // vline is inside the sprite display clip (16-239)
    input  logic             half,        // pixel line buffer half to write

    input  logic [5:0][7:0]  scroll,      // H1 V1 H2 V2 H3 V3
    input  logic [1:0][7:0]  colorbank,
    input  logic       [7:0] video_mode,
    input  logic       [4:0] video_pri,
    input  logic             kikstart,

    output logic      [13:0] chr_addr,    // character RAM + tilemap
    input  logic       [7:0] chr_q,
    output logic       [6:0] csc_addr,    // column scroll 00-5F
    input  logic       [7:0] csc_q,
    output logic       [7:0] spr_addr,    // sprite RAM
    input  logic       [7:0] spr_q,
    output logic       [8:0] lsc_addr,    // Kick Start line scroll 000-1FF
    input  logic       [7:0] lsc_q,
    output logic       [7:0] prom_addr,   // priority PROM
    input  logic       [7:0] prom_d,

    output logic       [7:0] sb_ra,       // sprite line buffer: port A read
    input  logic       [7:0] sb_q,
    output logic       [7:0] sb_wa,       // port B write
    output logic       [7:0] sb_wd,
    output logic             sb_we,

    output logic       [8:0] lb_wa,       // pixel line buffer write
    output logic       [5:0] lb_wd,
    output logic             lb_we,

    output logic       [2:0] sl_hit,      // sprite over opaque playfield k, this clock

    output logic             rs_we,       // raw sprite row to the sprite / sprite checker
    output logic       [4:0] rs_idx,      // sprite slot 0-23 (sprites 00-0F, 18-1F)
    output logic             rs_act,
    output logic      [15:0] rs_mask,     // bit n = opaque at x = sx + n
    output logic       [7:0] rs_sx,
    output logic             rs_sy7,
    output logic             ss_go,       // all raw rows of this line written

    output logic             busy
);

typedef enum logic [3:0] {
    S_CLR, S_IDLE, S_PRI, S_SRD, S_SGEO, S_SFD, S_SDR, S_SFR, S_SNXT, S_CF, S_CMP
} st_t;

st_t              st;
logic       [7:0] step;
logic       [4:0] sn;              // sprite loop index 0-23
logic       [4:0] grp;             // compose group 0-31
logic       [5:0] fn;              // column fetches done 0-33

// registers sampled on go
logic       [7:0] v;
logic             vd, hf, ks;
logic [5:0][7:0]  sc;
logic [1:0][7:0]  cb;
logic       [7:0] md;
logic       [4:0] pr;

logic             flx, fly, page, spr_on;
logic       [2:0] en;
logic       [2:0] bnk;             // character bank per playfield

// priority
logic [3:0][1:0]  ord;             // ord[3] drawn last (top); 0 sprites, 1-3 playfields 1-3
logic       [3:0] pmsk;
logic       [1:0] pdat;
logic       [7:0] ksq1, ksq2;

// per playfield: effective X scroll (pixel x shows source column (x - sxe) & 255)
logic [2:0][7:0]  sxe;
logic [2:0][7:0]  sxn;             // normal mode, from the scroll registers
logic [2:0][2:0]  sxn_fine;
logic [2:0][7:0]  sxn_crs;
logic [2:0][7:0]  sxk;             // Kick Start
logic [2:0][7:0]  off;             // source x at pixel 0
logic [2:0][7:0]  kspy;            // Kick Start source row
logic       [8:0] ks_idx1, ks_idx2;

// sprite
logic [3:0][7:0]  sbt;             // sprite RAM bytes x, y, attr, code
logic       [4:0] jj;              // sprite slot
logic       [4:0] which;
logic       [7:0] g_sx_c, g_sy_c, g_sxd_c, g_syd_c;
logic       [8:0] g_rowd_c, g_rowr_c;
logic             g_valid_c;
logic       [7:0] g_sxd, g_sx;
logic       [3:0] g_rrd, g_rrr;
logic             g_actr, g_fxd, g_fxr, g_sy7, g_bnk, g_cbit;
logic       [5:0] g_code;
logic [5:0][7:0]  pl;              // display row: plane 0 L/R, plane 1 L/R, plane 2 L/R
logic       [7:0] ml, mr;          // raw row: planes OR-ed, left / right half
logic      [15:0] mraw;

// sprite draw
logic       [3:0] dk;
logic       [8:0] dx9;
logic       [3:0] dcol;
logic       [2:0] dpix;
logic             dclip, ddisp, dcoll;

// column fetch
logic [2:0][4:0]  col;             // source column of this fetch
logic [2:0][7:0]  yq;              // flipped source row Y'
logic [2:0][7:0]  cd;              // tile codes
logic [2:0][23:0] nw;              // new column: p2 p1 p0
logic [2:0][23:0] wa, wb;          // window: column of this group / the next one
logic       [7:0] ycalc;
logic       [7:0] cf_syp;
logic       [1:0] cs_k;            // playfield of the column scroll byte arriving this step
logic       [1:0] tl_k;            // playfield of the tile read this step
logic       [1:0] cf_k;            // playfield of the pattern read this step
logic       [1:0] cf_p;            // pattern plane of this step (2, 1, 0)
logic       [4:0] xcol;            // flipped tile column of the tile read

// compose
logic       [2:0] ci;
logic [2:0][3:0]  cm_s;            // source pixel offset in the two-column window
logic [2:0][23:0] cm_w;
logic [2:0][2:0]  cm_b;
logic [2:0][2:0]  lpix;
logic       [3:0] opq;
logic [3:0][5:0]  pen;
logic       [5:0] fpen;
logic             unused_ok;

function automatic logic [1:0] psel(input logic [3:0] d, input logic hi);
    psel = hi ? d[3:2] : d[1:0];
endfunction

// sprite pattern byte: bank + plane + code * 32 + row (rows 8-15 at +16) + half * 8
function automatic logic [13:0] spr_byte(input logic bk, input logic [1:0] plane, input logic hlf,
                                         input logic [5:0] code, input logic [3:0] rr);
    logic [13:0] b;
    b = {3'b000, code, rr[3], hlf, rr[2:0]};
    if (plane == 2'd1) b = b + 14'h0800;
    if (plane == 2'd2) b = b + 14'h1000;
    if (bk)            b = b + 14'h1800;
    spr_byte = b;
endfunction

// character pattern byte: bank + plane + code * 8 + row
function automatic logic [13:0] chr_byte(input logic bk, input logic [1:0] plane, input logic [7:0] code,
                                         input logic [2:0] row);
    logic [13:0] b;
    b = {3'b000, code, row};
    if (plane == 2'd1) b = b + 14'h0800;
    if (plane == 2'd2) b = b + 14'h1000;
    if (bk)            b = b + 14'h1800;
    chr_byte = b;
endfunction

// pixel c of a 16-pixel sprite row (planes 0 L/R, 1 L/R, 2 L/R)
function automatic logic [2:0] spix(input logic [5:0][7:0] p, input logic [3:0] c);
    logic [2:0] r;
    r[0] = c[3] ? p[1][c[2:0]] : p[0][c[2:0]];
    r[1] = c[3] ? p[3][c[2:0]] : p[2][c[2:0]];
    r[2] = c[3] ? p[5][c[2:0]] : p[4][c[2:0]];
    spix = r;
endfunction

function automatic logic [15:0] rev16(input logic [15:0] a);
    logic [15:0] r;
    for (int i = 0; i < 16; i++) r[i] = a[15 - i];
    rev16 = r;
endfunction

assign flx    = md[0];
assign fly    = md[1];
assign page   = md[2];
assign spr_on = md[7];
assign en     = md[6:4];
assign bnk    = {cb[1][3], cb[0][7], cb[0][3]};
assign pdat   = psel(prom_d[3:0], pr[4]);

assign busy = (st != S_IDLE);

// normal-mode X scroll: -(S & F8) + ((S + fudge1) & 7) + fudge2, HINV: +(S & F8); fudge1 3 / 1 / -1, fudge2 8 / 10 / 12
always_comb begin
    for (int k = 0; k < 3; k++) begin
        sxn_fine[k] = sc[2 * k][2:0] + ((k == 0) ? 3'd3 : (k == 1) ? 3'd1 : 3'd7);
        sxn_crs[k]  = {sc[2 * k][7:3], 3'b000};
        sxn[k]      = (flx ? sxn_crs[k] : (8'd0 - sxn_crs[k])) + {5'd0, sxn_fine[k]} +
                      ((k == 0) ? 8'd8 : (k == 1) ? 8'd10 : 8'd12);
    end
end

// Kick Start: source row = line - V scroll; playfields 2 / 3 take their X scroll from line scroll RAM 000 / 100
always_comb begin
    for (int k = 0; k < 3; k++) kspy[k] = v - sc[2 * k + 1];
    ks_idx1 = {1'b0, fly ? (8'd0 - kspy[1]) : (kspy[1] - 8'd1)};
    ks_idx2 = {1'b1, fly ? (8'd0 - kspy[2]) : (kspy[2] - 8'd1)};
    sxk[0]  = 8'd0;
    sxk[1]  = fly ? (ksq1 + (sc[2] + 8'h0a)) : (8'hff - ksq1 - (sc[2] - 8'h10));
    sxk[2]  = fly ? (ksq2 + (sc[4] + 8'h0c)) : (8'hff - ksq2 - (sc[4] - 8'h12));
end

always_comb begin
    for (int k = 0; k < 3; k++) off[k] = 8'd0 - sxe[k];
end

// sprite slot of loop index sn: 22, 21 .. 0, then 23 (slot = sprite 00-0F, 18-1F)
assign jj    = (sn == 5'd23) ? 5'd23 : (5'd22 - sn);
assign which = (jj < 5'd16) ? jj : {2'b11, jj[2:0]};

// sprite geometry from the four sprite RAM bytes
always_comb begin
    g_sx_c    = sbt[0] - 8'd1;
    g_sy_c    = 8'd240 - sbt[1];
    g_valid_c = (g_sy_c < 8'd240);
    g_sxd_c   = flx ? (8'd238 - g_sx_c) : g_sx_c;
    g_syd_c   = fly ? (8'd242 - g_sy_c) : g_sy_c;
    g_rowd_c  = {1'b0, v} - {1'b0, g_syd_c};
    g_rowr_c  = {1'b0, v} - {1'b0, g_sy_c};
end

// sprite draw: pixel dk = step - 1
always_comb begin
    dk    = step[3:0] - 4'd1;
    dx9   = {1'b0, g_sxd} + {5'd0, dk};
    dcol  = g_fxd ? ~dk : dk;
    dpix  = spix(pl, dcol);
    dclip = flx ? (dx9[7:0] >= 8'd1 && dx9[7:0] <= 8'd252) : (dx9[7:0] >= 8'd3 && dx9[7:0] <= 8'd254);
    ddisp = vd && (dpix != 3'd0) && dclip;
    dcoll = (dpix != 3'd0) && !dx9[8];
end

assign mraw = {mr | chr_q, ml};

// column fetch schedule (step): 0-2 column scroll reads, 1-3 rows in, 2-4 tile reads, 3-5 codes in,
// 5-13 pattern reads (playfield 1 p2 p1 p0, 2, 3), 6-14 pattern bytes in
always_comb begin
    for (int i = 0; i < 3; i++) col[i] = off[i][7:3] + fn[4:0];
    cs_k = (step == 8'd1) ? 2'd0 : (step == 8'd2) ? 2'd1 : 2'd2;
    if (ks)
        cf_syp = kspy[cs_k];
    else if (fly)
        cf_syp = v - csc_q - sc[2 * cs_k + 1];
    else
        cf_syp = v + csc_q + sc[2 * cs_k + 1];
    ycalc = fly ? ~cf_syp : cf_syp;
    tl_k  = (step == 8'd2) ? 2'd0 : (step == 8'd3) ? 2'd1 : 2'd2;
    xcol  = flx ? ~col[tl_k] : col[tl_k];
    cf_k  = (step <= 8'd7) ? 2'd0 : (step <= 8'd10) ? 2'd1 : 2'd2;
    cf_p  = (step == 8'd5 || step == 8'd8 || step == 8'd11) ? 2'd2 :
            (step == 8'd6 || step == 8'd9 || step == 8'd12) ? 2'd1 : 2'd0;
end

// compose pixel ci = step - 1 of group grp
always_comb begin
    ci = step[2:0] - 3'd1;
    for (int k = 0; k < 3; k++) begin
        cm_s[k] = {1'b0, off[k][2:0]} + {1'b0, ci};
        cm_w[k] = cm_s[k][3] ? wb[k] : wa[k];
        cm_b[k] = flx ? ~cm_s[k][2:0] : cm_s[k][2:0];
        lpix[k] = {cm_w[k][{2'b10, cm_b[k]}], cm_w[k][{2'b01, cm_b[k]}], cm_w[k][{2'b00, cm_b[k]}]};
    end
    opq[0] = (sb_q[2:0] != 3'd0);
    opq[1] = en[0] && (lpix[0] != 3'd0);
    opq[2] = en[1] && (lpix[1] != 3'd0);
    opq[3] = en[2] && (lpix[2] != 3'd0);
    pen[0] = {cb[1][5:4], sb_q[3], sb_q[2:0]};
    pen[1] = {cb[0][2:0], lpix[0]};
    pen[2] = {cb[0][6:4], lpix[1]};
    pen[3] = {cb[1][2:0], lpix[2]};
    if (opq[ord[3]])      fpen = pen[ord[3]];
    else if (opq[ord[2]]) fpen = pen[ord[2]];
    else if (opq[ord[1]]) fpen = pen[ord[1]];
    else if (opq[ord[0]]) fpen = pen[ord[0]];
    else                  fpen = {cb[1][2:0], 3'b000};
end

// RAM / PROM addresses and line buffer writes
always_comb begin
    chr_addr  = 14'd0;
    csc_addr  = 7'd0;
    spr_addr  = {page, which, step[1:0]};
    lsc_addr  = (step == 8'd0) ? ks_idx1 : ks_idx2;
    prom_addr = {pr[3:0], pmsk};
    sb_ra     = 8'd0;
    sb_wa     = 8'd0;
    sb_wd     = 8'd0;
    sb_we     = 1'b0;
    lb_wa     = {hf, grp, ci};
    lb_wd     = fpen;
    lb_we     = 1'b0;
    sl_hit    = 3'b000;
    rs_we     = 1'b0;
    rs_idx    = jj;
    rs_act    = 1'b0;
    rs_mask   = g_fxr ? rev16(mraw) : mraw;
    rs_sx     = g_sx;
    rs_sy7    = g_sy7;
    case (st)
        S_CLR: begin
            sb_ra = ~step;
            sb_wa = step;
            sb_we = 1'b1;
        end
        S_SGEO: rs_we = 1'b1;
        S_SFD:  chr_addr = spr_byte(g_bnk, step[2:1], step[0], g_code, g_rrd);
        S_SFR: begin
            chr_addr = spr_byte(g_bnk, step[2:1], step[0], g_code, g_rrr);
            if (step == 8'd6) begin
                rs_we  = 1'b1;
                rs_act = 1'b1;
            end
        end
        S_SDR: begin
            sb_ra = g_sxd + {4'd0, step[3:0]};
            if (step != 8'd0) begin
                sb_wa = dx9[7:0];
                sb_wd = {sb_q[7] | dcoll, 3'b000, ddisp ? {g_cbit, dpix} : sb_q[3:0]};
                sb_we = ddisp | dcoll;
            end
        end
        S_CF: begin
            if (step <= 8'd2) csc_addr = {step[1:0], fly ? ~col[step[1:0]] : col[step[1:0]]};
            if (step >= 8'd2 && step <= 8'd4)
                chr_addr = {2'b11, tl_k + 2'd1, yq[tl_k][7:3], xcol};
            else if (step >= 8'd5 && step <= 8'd13)
                chr_addr = chr_byte(bnk[cf_k], cf_p, cd[cf_k], yq[cf_k][2:0]);
        end
        S_CMP: begin
            sb_ra = {grp, step[2:0]};
            if (step != 8'd0) begin
                sb_wa = {grp, ci};
                sb_we = 1'b1;
                lb_we = 1'b1;
                if (sb_q[7]) sl_hit = opq[3:1];
            end
        end
        default: ;
    endcase
end

assign ss_go = (st == S_SNXT) && (sn == 5'd23);

assign unused_ok = ^{sb_q[6:4], md[3], prom_d[7:4]};

always_ff @(posedge clk) begin
    if (reset) begin
        st   <= S_CLR;
        step <= 8'd0;
        sn   <= 5'd0;
        grp  <= 5'd0;
        fn   <= 6'd0;
    end else begin
        case (st)
            S_CLR: begin
                step <= step + 8'd1;
                if (step == 8'd255) st <= S_IDLE;
            end

            S_IDLE: begin
                step <= 8'd0;
                if (go) begin
                    v  <= vline;
                    vd <= vdisp;
                    hf <= half;
                    sc <= scroll;
                    cb <= colorbank;
                    md <= video_mode;
                    pr <= video_pri;
                    ks <= kikstart;
                    pmsk <= 4'd0;
                    st <= S_PRI;
                end
            end

            S_PRI: begin
                step <= step + 8'd1;
                case (step)
                    8'd1: begin
                        ord[3] <= pdat;
                        pmsk   <= 4'd1 << pdat;
                        ksq1   <= lsc_q;
                    end
                    8'd2: ksq2 <= lsc_q;
                    8'd3: begin
                        ord[2] <= pdat;
                        pmsk   <= pmsk | (4'd1 << pdat);
                    end
                    8'd5: begin
                        ord[1] <= pdat;
                        pmsk   <= pmsk | (4'd1 << pdat);
                    end
                    8'd7: begin
                        ord[0] <= pdat;
                        sxe    <= ks ? sxk : sxn;
                        sn     <= 5'd0;
                        step   <= 8'd0;
                        st     <= S_SRD;
                    end
                    default: ;
                endcase
            end

            S_SRD: begin
                step <= step + 8'd1;
                case (step)
                    8'd1: sbt[0] <= spr_q;
                    8'd2: sbt[1] <= spr_q;
                    8'd3: sbt[2] <= spr_q;
                    8'd4: begin
                        sbt[3] <= spr_q;
                        st     <= S_SGEO;
                    end
                    default: ;
                endcase
            end

            S_SGEO: begin
                g_sx   <= g_sx_c;
                g_sy7  <= g_sy_c[7];
                g_sxd  <= g_sxd_c;
                g_actr <= spr_on && g_valid_c && (g_rowr_c[8:4] == 5'd0);
                g_fxd  <= sbt[2][0] ^ flx;
                g_fxr  <= sbt[2][0];
                g_rrd  <= (sbt[2][1] ^ fly) ? ~g_rowd_c[3:0] : g_rowd_c[3:0];
                g_rrr  <= sbt[2][1] ? ~g_rowr_c[3:0] : g_rowr_c[3:0];
                g_cbit <= sbt[2][2];
                g_code <= sbt[3][5:0];
                g_bnk  <= sbt[3][6];
                step   <= 8'd0;
                if (spr_on && g_valid_c && (g_rowd_c[8:4] == 5'd0))
                    st <= S_SFD;
                else if (spr_on && g_valid_c && (g_rowr_c[8:4] == 5'd0))
                    st <= S_SFR;
                else
                    st <= S_SNXT;
            end

            S_SFD: begin
                step <= step + 8'd1;
                if (step != 8'd0) pl[step[2:0] - 3'd1] <= chr_q;
                if (step == 8'd6) begin
                    step <= 8'd0;
                    st   <= S_SDR;
                end
            end

            S_SDR: begin
                step <= step + 8'd1;
                if (step == 8'd16) begin
                    step <= 8'd0;
                    st   <= g_actr ? S_SFR : S_SNXT;
                end
            end

            S_SFR: begin
                step <= step + 8'd1;
                if (step == 8'd0) begin
                    ml <= 8'd0;
                    mr <= 8'd0;
                end else if (step[0]) begin
                    ml <= ml | chr_q;
                end else begin
                    mr <= mr | chr_q;
                end
                if (step == 8'd6) begin
                    step <= 8'd0;
                    st   <= S_SNXT;
                end
            end

            S_SNXT: begin
                step <= 8'd0;
                if (sn == 5'd23) begin
                    fn  <= 6'd0;
                    grp <= 5'd0;
                    st  <= S_CF;
                end else begin
                    sn <= sn + 5'd1;
                    st <= S_SRD;
                end
            end

            S_CF: begin
                step <= step + 8'd1;
                if (step >= 8'd1 && step <= 8'd3) yq[cs_k] <= ycalc;
                case (step)
                    8'd3:  cd[0] <= chr_q;
                    8'd4:  cd[1] <= chr_q;
                    8'd5:  cd[2] <= chr_q;
                    8'd6:  nw[0][23:16] <= chr_q;
                    8'd7:  nw[0][15:8]  <= chr_q;
                    8'd8:  nw[0][7:0]   <= chr_q;
                    8'd9:  nw[1][23:16] <= chr_q;
                    8'd10: nw[1][15:8]  <= chr_q;
                    8'd11: nw[1][7:0]   <= chr_q;
                    8'd12: nw[2][23:16] <= chr_q;
                    8'd13: nw[2][15:8]  <= chr_q;
                    8'd14: begin
                        wa    <= wb;
                        wb[0] <= nw[0];
                        wb[1] <= nw[1];
                        wb[2] <= {nw[2][23:8], chr_q};
                        fn    <= fn + 6'd1;
                        step  <= 8'd0;
                        st    <= (fn == 6'd0) ? S_CF : S_CMP;
                    end
                    default: ;
                endcase
            end

            S_CMP: begin
                step <= step + 8'd1;
                if (step == 8'd8) begin
                    step <= 8'd0;
                    if (grp == 5'd31) begin
                        st <= S_IDLE;
                    end else begin
                        grp <= grp + 5'd1;
                        st  <= S_CF;
                    end
                end
            end

            default: st <= S_IDLE;
        endcase
    end
end

endmodule
