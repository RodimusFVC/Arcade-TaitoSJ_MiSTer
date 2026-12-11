//============================================================================
//  changela_video - Change Lanes video: river and two tree generators (32-step PROM state machine per line feeding
//  a nibble "math train", then a horizontal stepper over tile RAM / ROM), 256 line sprites (OBJ0), the text layer
//  (OBJ1, fine-scrolled through a 4 x 8-bit register file), collision flags and the 64 x 9-bit colour RAM.
//  Copyright (C) 2026 Rodimus
//  Based on MAME changela.cpp (Jarek Burczynski, Phil Stroffolino, Tomasz Slanina, Adam Bousley, GPL-2.0+)
//
//  Raster 318 x 262 at 5 MHz, visible x 8-255, lines 32-255. Line sy (0-255) is computed during line
//  sy, starting at its first pixel: the three state machines, the sprite pass into the sprite line buffer, then the
//  three generators in step (4 clocks a pixel), composed with the sprites into a pen line buffer. Line sy is shown
//  during line sy + 1; the text layer and the colour RAM are read while it is shown. The pen goes through the
//  dispatcher's flip frame buffer (fb_*: ROT180 flag ^ CRT flip turns it, one frame later) before the colour RAM.
//  Memories (pools, through the board): RAM block 1 port B = river RAM 000-7FF, tree RAM 800-FFF, state RAM 1000-10BF
//  (three copies of 64); block 8 port A = tree state RAM 2 (2 x 32); block 6 port B = sprite RAM; block 3 = sprite line
//  buffer; block 7 = pen line buffer (two lines); block 5 port B = text RAM; blocks 2 / 4 port B = colour RAM bits 7-0
//  / 8 (stored active high); PROM block = state machine PROM; video ROM store ports 0 / 1.
//============================================================================

module changela_video
(
    input  logic        clk,
    input  logic        reset,              // core reset: raster
    input  logic        rst,                // board reset (core reset or watchdog): machine registers
    input  logic        pix_ce,

    input  logic  [7:0] horizon,            // CB00
    input  logic  [1:0] slope_bank,         // CA00 bits 1-0
    input  logic  [1:0] tree_en,            // C900 bits 5-4
    input  logic        col_rst_n,          // LS259 Q0: 0 = bank / shore collision flags held clear
    input  logic        tcol_rst_n,         // LS259 Q5: 0 = tree collision flags held clear

    output logic        line_start,         // one clk at the first pixel of line vpos
    output logic  [8:0] vpos,
    output logic  [4:0] col_flags,          // {tree 1, tree 0, left bank, right bank, boat on shore}

    input  logic  [3:0] h_adj,
    input  logic  [3:0] v_adj,
    output logic  [7:0] video_r,
    output logic  [7:0] video_g,
    output logic  [7:0] video_b,
    output logic        video_hs,
    output logic        video_vs,
    output logic        video_hblank,
    output logic        video_vblank,

    output logic  [7:0] fb_din,             // pen and blanking to the flip frame buffer (dispatcher crt_flip_ddr) ...
    output logic        fb_hbl,
    output logic        fb_vbl,
    input  logic  [7:0] fb_dout,            // ... and back, one ce_pix later (turned 180 degrees while it is enabled)
    input  logic        fb_ohbl,
    input  logic        fb_ovbl,

    output logic [13:0] s1_a,               // RAM block 1, port B
    output logic        s1_we,
    output logic  [7:0] s1_wd,
    input  logic  [7:0] s1_q,
    output logic  [7:0] t2_a,               // RAM block 8, port A
    output logic        t2_we,
    output logic  [7:0] t2_wd,
    input  logic  [7:0] t2_q,
    output logic  [9:0] sp_a,               // RAM block 6, port B
    input  logic  [7:0] sp_q,
    output logic  [7:0] oa_a,               // RAM block 3, port A (write)
    output logic        oa_we,
    output logic  [7:0] oa_wd,
    output logic  [7:0] ob_a,               // RAM block 3, port B
    output logic        ob_we,
    output logic  [7:0] ob_wd,
    input  logic  [7:0] ob_q,
    output logic  [8:0] ca_a,               // RAM block 7, port A (write)
    output logic        ca_we,
    output logic  [7:0] ca_wd,
    output logic  [8:0] cb_a,               // RAM block 7, port B (read)
    input  logic  [7:0] cb_q,
    output logic [10:0] vr_a,               // RAM block 5, port B
    input  logic  [7:0] vr_q,
    output logic  [5:0] pal_a,              // RAM blocks 2 / 4, port B
    input  logic  [7:0] pal_lo,
    input  logic  [7:0] pal_hi,
    output logic  [7:0] pr_a,               // state machine PROM
    input  logic  [7:0] pr_q,
    output logic [16:0] v0_a,               // video ROM store port 0
    input  logic  [7:0] v0_q,
    output logic [16:0] v1_a,               // video ROM store port 1
    input  logic  [7:0] v1_q
);

// video ROM store layout (tools/gen_mra.py VSTORE)
localparam logic [16:0] OBJ0  = 17'h00000;
localparam logic [16:0] TILES = 17'h08000;
localparam logic [16:0] TREE  = 17'h0C000;
localparam logic [16:0] OBJ1  = 17'h0F000;
localparam logic [16:0] SLOPE = 17'h10000;

/////////////////////////////  Raster  /////////////////////////////

// the reference screen starts at the first line of vertical blank: the raster starts at line 256 and reaches line 0
// VSTART pixels after reset: 6 lines (1908) + 4 for the T80's first fetch; 1910 diverges from the reference bus at
// its first V8 poll, 1912 locks (measured)
localparam int VSTART = 1912;
logic [8:0] hcnt, vcnt;
logic [3:0] vhold;

always_ff @(posedge clk) begin
    line_start <= 1'b0;
    if (reset) begin
        hcnt  <= 9'((VSTART < 1908) ? 1908 - VSTART : 0);
        vcnt  <= 9'd256;
        vhold <= 4'((VSTART > 1908) ? VSTART - 1908 : 0);
    end else if (pix_ce && vhold != 4'd0) begin
        vhold <= vhold - 4'd1;
    end else if (pix_ce) begin
        if (hcnt == 9'd317) begin
            hcnt       <= 9'd0;
            vcnt       <= (vcnt == 9'd261) ? 9'd0 : vcnt + 9'd1;
            line_start <= 1'b1;
        end else begin
            hcnt <= hcnt + 9'd1;
        end
    end
end

assign vpos = vcnt;

logic [1:0] kk;                             // 4-clock slot phase (store port 0: k 0 = text layer, k 1-2 = generators)
always_ff @(posedge clk) kk <= kk + 2'd1;

/////////////////////////////  Line engine  /////////////////////////////

typedef enum logic [3:0] {E_IDLE, E_SMPRE, E_SMA, E_SMB, E_SMEND, E_SP0, E_SP1, E_SPT, E_SP3, E_SPX, E_SPD, E_GWAIT,
                          E_GEN} est_t;
est_t        est;

logic  [7:0] sy;
logic  [1:0] bank_l, ten_l;
logic  [7:0] vcr, vct;                      // river / tree vertical counters
logic  [1:0] tree_on, allff;
logic        prio;
logic  [4:0] cflag, pend;

// state machine
logic  [1:0] m;
logic  [4:0] si;
logic  [7:0] prev, cur_q;
logic  [3:0] rc, oc;
logic        carry, tcarry;
logic  [7:0] hosc;
logic  [3:0] pre0, pre1, pre2, tt0, tt1, tt2;
logic  [3:0] mt [10];
logic  [5:0] sram_aq;
logic  [4:0] r2_aq;

// generator constants per machine (0 river, 1 tree 0, 2 tree 1)
logic  [7:0] g_r   [3];
logic        g_sk  [3];
logic  [8:0] g_hc0 [3];
logic  [8:0] g_tv  [3];
logic [11:0] g_th0 [3];
logic  [8:0] hc    [3];
logic [11:0] th    [3];
logic [11:0] thp   [3];

// sprite pass
logic  [7:0] sn, b0r, tile, xpos;
logic  [7:0] dsum;
logic  [4:0] dj;

// generator pass
logic  [8:0] gs;
logic  [3:0] rcol, t1pix;
logic        prev_riv;

wire        preload = sy < 8'd32;
wire  [7:0] vc      = (m == 2'd0) ? vcr : vct;
wire        ton_m   = (m == 2'd2) ? tree_on[1] : tree_on[0];

// ---- state machine step, phase A: counters and addresses from the PROM byte
wire  [7:0] curr    = pr_q;
wire  [3:0] rc_n    = prev[7] ? rc + 4'd1 : rc;
wire  [3:0] oc_n    = (curr[6] && !prev[6]) ? oc + 4'd1 : oc;
wire  [4:0] sum_p   = {1'b0, pre1} + {1'b0, pre2} + {4'd0, carry};
wire  [4:0] sum_t   = {1'b0, tt1} + {1'b0, tt2} + {4'd0, tcarry};
wire        carry_n = curr[3] && (prev[1] ? sum_p[4] : carry);
wire        tcar_n  = curr[3] && (prev[1] ? sum_t[4] : tcarry);
wire [10:0] slope_a = {bank_l, vc[6:1], oc_n[3:1]};
wire  [5:0] sram_a  = {~(curr[0] & curr[6] & preload), rc_n, curr[5]};
wire  [4:0] r2_a    = {rc_n, curr[5]};

// ---- phase B: data back
wire  [3:0] romnib  = oc[0] ? v1_q[7:4] : v1_q[3:0];
wire  [3:0] ramv    = s1_q[3:0];
wire  [3:0] ram2v   = t2_q[3:0];
wire        g_a     = cur_q == 8'h01 || cur_q == 8'h09 || cur_q == 8'h19 || cur_q == 8'h0D || cur_q == 8'h8D;
wire        g_b     = cur_q == 8'h0F || cur_q == 8'h2F;
wire        g_c     = cur_q == 8'h4D || cur_q == 8'h69 || cur_q == 8'h6D || cur_q == 8'hC5 || cur_q == 8'hCD;
wire        g_d     = cur_q == 8'hEA || cur_q == 8'hEE;
wire  [3:0] dval    = vc[0] ? pre1 : sum_p[3:0];
wire        mux82   = ton_m ? !cur_q[2] : !vc[0];
wire  [3:0] tval    = mux82 ? sum_t[3:0] : tt1;
wire  [3:0] pre0_n  = g_a ? romnib : g_c ? ramv : pre0;
logic [3:0] tt0_n, mt0_n, r2_wd;
logic       r2_we;

always_comb begin
    tt0_n = tt0;
    mt0_n = mt[0];
    r2_we = 1'b0;
    r2_wd = 4'd0;
    if (m == 2'd0) begin
        if (g_b) mt0_n = romnib;
        if (g_d) mt0_n = dval;
    end else if (!ton_m) begin
        if (g_a || g_c) begin tt0_n = pre0_n; r2_we = 1'b1; r2_wd = pre0_n; end
        if (g_b) begin mt0_n = romnib; r2_we = 1'b1; r2_wd = romnib; end
        if (g_d) begin mt0_n = tval;   r2_we = 1'b1; r2_wd = tval;   end
    end else begin
        if (g_a || g_c) tt0_n = ram2v;
        if (g_b) mt0_n = ram2v;
        if (g_d) begin mt0_n = tval; r2_we = 1'b1; r2_wd = tval; end
    end
end

// ---- generator step (one of the 1 / 4 counts per pixel)
function automatic [20:0] gstep(input logic [8:0] h, input logic [11:0] t, input logic [7:0] r, input logic sk);
    logic [11:0] tn;
    logic  [8:0] hn;
    if (h > 9'h0FF) begin
        tn = t + 12'd1;
        hn = {1'b0, r} - {8'd0, sk & tn[0]};
    end else begin
        tn = t;
        hn = h + 9'd1;
    end
    gstep = {hn, tn};
endfunction

function automatic [10:0] tram_a(input logic [11:0] t, input logic [8:0] v);
    tram_a = {v[8:4], t[8:3]};
endfunction

function automatic [12:0] trom_a(input logic [7:0] c, input logic [11:0] t, input logic [8:0] v);
    trom_a = {c[6:0], v[3:0], t[2:1]};
endfunction

wire [7:0] gp     = gs[7:0] - 8'd1;            // pixel whose fetch runs in slot gs
wire       g_iter = gs < 9'd256 && (kk == 2'd0 || gs >= 9'd16);
wire       g_fet  = gs != 9'd0;

// sprite pass: hit test on the second byte, ROM address of byte dj
wire [8:0] sdiff  = {1'b0, sy} - {1'b0, 8'd0 - sp_q};
wire       s_hit  = !sdiff[8] && sdiff[7:0] <= {3'd0, b0r[4:0]};
wire       s_vr   = b0r[7], s_hr = b0r[6], s_hs = b0r[5];
wire       s_a8   = tile[1] ^ (s_hs & ~s_hr);
wire       s_a7   = ((s_vr ^ dsum[4]) & b0r[4]) | ~tile[0];
wire [14:0] s_rom = ({tile[7:2], s_a8, s_a7, dsum[3:0], dj[2:0]} ^ (s_vr ? 15'h0078 : 15'h0000)) ^
                    (dj[3] ? 15'h0100 : 15'h0000);
wire [4:0] dn     = s_hs ? 5'd16 : 5'd8;
wire [4:0] dp     = dj - 5'd1;                 // byte whose data is back
wire [3:0] i_hi   = {dp[2:0], 1'b0} ^ (s_hr ? 4'hF : 4'h0);
wire [3:0] i_lo   = {dp[2:0], 1'b1} ^ (s_hr ? 4'hF : 4'h0);
wire [8:0] x_hi   = {1'b0, xpos} + {5'd0, i_hi} + (dp[3] ? 9'd16 : 9'd0);
wire [8:0] x_lo   = {1'b0, xpos} + {5'd0, i_lo} + (dp[3] ? 9'd16 : 9'd0);

// generator pass: tree pixel logic on the ROM byte
function automatic [5:0] tree_px(input logic [7:0] b, input logic h0, input logic on_in, input logic en);
    // -> {tree on, all-0F still, pixel nibble}
    logic on;
    logic [3:0] c;
    on = on_in | (en && b[7:4] == 4'd0);
    c  = h0 ? b[3:0] : b[7:4];
    tree_px = {on, !(on && c != 4'hF), (on && c != 4'h0 && c != 4'hF) ? c : 4'h0};
endfunction

wire [5:0] t1r    = tree_px(v1_q, thp[2][0], tree_on[1], !vct[7] && ten_l[1]);
wire [5:0] t0r    = tree_px(v0_q, thp[1][0], tree_on[0], !vct[7] && ten_l[0]);
wire [3:0] rnib   = thp[0][0] ? v0_q[3:0] : v0_q[7:4];
wire [3:0] t0pix  = t0r[3:0];
wire [3:0] o0     = ob_q[3:0];
wire [3:0] tfirst = prio ? t1pix : t0pix;
wire [3:0] tsec   = prio ? t0pix : t1pix;
wire       riv    = rcol == 4'h8 || rcol == 4'h9 || rcol == 4'hA;
logic [5:0] pen_c;

always_comb begin
    pen_c = {2'b00, rcol};
    if (o0 != 4'd0)     pen_c = {2'b01, o0};
    if (tfirst != 4'd0) pen_c = {2'b11, tfirst};
    if (tsec != 4'd0)   pen_c = {2'b11, tsec};
end

wire       chk    = sy >= 8'd32 && gp != 8'd0 && o0 == 4'h4;

always_ff @(posedge clk) begin
    if (rst) begin
        vcr     <= 8'd0;
        vct     <= 8'd0;
        tree_on <= 2'b00;
        cflag   <= 5'd0;
    end
    case (est)
        E_IDLE: ;

        E_SMPRE: begin
            prev   <= 8'd0;
            rc     <= 4'd0;
            oc     <= 4'd0;
            carry  <= 1'b0;
            tcarry <= 1'b0;
            hosc   <= 8'd0;
            pre0   <= 4'd0; pre1 <= 4'd0; pre2 <= 4'd0;
            tt0    <= 4'd0; tt1  <= 4'd0; tt2  <= 4'd0;
            for (int j = 0; j < 10; j++) mt[j] <= 4'd0;
            si     <= 5'd0;
            est    <= E_SMA;
        end

        E_SMA: begin
            cur_q   <= curr;
            rc      <= rc_n;
            oc      <= oc_n;
            carry   <= carry_n;
            tcarry  <= tcar_n;
            if (prev[4]) hosc <= {mt[8], mt[9]};
            sram_aq <= sram_a;
            r2_aq   <= r2_a;
            est     <= E_SMB;
        end

        E_SMB: begin
            pre0  <= pre0_n;
            tt0   <= tt0_n;
            mt[0] <= mt0_n;
            if (cur_q[1]) begin
                mt[1] <= mt0_n;
                for (int j = 2; j < 10; j++) mt[j] <= mt[j - 1];
            end else begin
                pre2 <= pre1;
                pre1 <= pre0_n;
                tt2  <= tt1;
                tt1  <= tt0_n;
            end
            prev <= cur_q;
            si   <= si + 5'd1;
            est  <= (si == 5'd31) ? E_SMEND : E_SMA;
        end

        E_SMEND: begin
            g_r[m]   <= {1'b1, mt[8], mt[9][3:1]};
            g_sk[m]  <= mt[9][0];
            g_hc0[m] <= {2'b01, hosc[7:1]};
            g_tv[m]  <= {mt[1][2:0], mt[2], mt[3][3:2]};
            g_th0[m] <= {3'd0, mt[5][0], mt[6], mt[7]} + 12'd4;
            if (m == 2'd0 && vcr == 8'h7F) prio <= mt[2][2];
            m   <= m + 2'd1;
            sn  <= 8'd0;
            est <= (m == 2'd2) ? E_SP0 : E_SMPRE;
        end

        // sprites: 2 clocks a sprite off the line, 4 + 8 / 16 + 1 on it
        E_SP0: est <= E_SP1;
        E_SP1: begin
            b0r <= sp_q;
            est <= E_SPT;
        end
        E_SPT: begin
            if (s_hit) begin
                dsum <= sdiff[7:0];
                est  <= E_SP3;
            end else begin
                sn  <= sn + 8'd1;
                est <= (sn == 8'd255) ? E_GWAIT : E_SP1;
            end
        end
        E_SP3: begin
            tile <= sp_q;
            est  <= E_SPX;
        end
        E_SPX: begin
            xpos <= sp_q;
            dj   <= 5'd0;
            est  <= E_SPD;
        end
        E_SPD: begin
            dj <= dj + 5'd1;
            if (dj == dn) begin
                sn  <= sn + 8'd1;
                est <= (sn == 8'd255) ? E_GWAIT : E_SP1;
            end
        end

        E_GWAIT: begin
            gs    <= 9'd0;
            allff <= 2'b11;
            pend  <= 5'd0;
            for (int g = 0; g < 3; g++) begin
                hc[g] <= g_hc0[g];
                th[g] <= g_th0[g];
            end
            if (kk == 2'd3) est <= E_GEN;
        end

        E_GEN: begin
            if (g_iter)
                for (int g = 0; g < 3; g++) {hc[g], th[g]} <= gstep(hc[g], th[g], g_r[g], g_sk[g]);
            if (g_fet) begin
                case (kk)
                    2'd0: for (int g = 0; g < 3; g++) thp[g] <= th[g];
                    2'd1: ;
                    2'd2: begin
                        rcol  <= vcr[7] ? 4'd0 : rnib;
                        t1pix <= t1r[3:0];
                        tree_on[1] <= t1r[5];
                        if (!t1r[4]) allff[1] <= 1'b0;
                    end
                    2'd3: begin
                        tree_on[0] <= t0r[5];
                        if (!t0r[4]) allff[0] <= 1'b0;
                        prev_riv <= riv;
                        if (chk) begin
                            if (t0pix != 4'd0) pend[3] <= 1'b1;
                            if (t1pix != 4'd0) pend[4] <= 1'b1;
                            if (!riv && prev_riv) pend[1] <= 1'b1;
                            if (riv && !prev_riv) pend[2] <= 1'b1;
                            if (riv) pend[0] <= 1'b1;
                        end
                    end
                endcase
            end
            if (kk == 2'd3) begin
                gs <= gs + 9'd1;
                if (gs == 9'd256) est <= E_IDLE;
            end
        end

        default: est <= E_IDLE;
    endcase

    // end of line: tree on drops on a line of all-0F pixels; collision flags (REF-APPROX block below)
    if (est == E_GEN && kk == 2'd3 && gs == 9'd256) begin
        if (allff[0] && t0r[4]) tree_on[0] <= 1'b0;
        if (allff[1]) tree_on[1] <= 1'b0;
        if (sy >= 8'd32) begin
            // REF-APPROX-20261203 begin: collisions are evaluated a whole line at a time and the flags change once
            // per line (the reference model's per-line scanline callback); here they change when the line's
            // computation ends, in the same line. The real board's per-pixel timing is not known (no schematic).
            cflag[4:3] <= (cflag[4:3] | (pend[4:3] | {t1pix != 4'd0 && chk, t0pix != 4'd0 && chk})) &
                          {2{tcol_rst_n}};
            cflag[2:0] <= (cflag[2:0] | pend[2:0] | (chk ? {riv && !prev_riv, !riv && prev_riv, riv} : 3'd0)) &
                          {3{col_rst_n}};
            // REF-APPROX-20261203 end
        end
    end

    // line start: latch the CPU registers, step the vertical counters
    if (line_start && vcnt < 9'd256) begin
        sy     <= vcnt[7:0];
        bank_l <= slope_bank;
        ten_l  <= tree_en;
        vcr    <= ((vcnt == 9'd32) ? horizon : vcr) + 8'd1;
        vct    <= ((vcnt == 9'd32) ? horizon : vct) + 8'd1;
        if (vcnt == 9'd32) tree_on <= 2'b00;
        m      <= 2'd0;
        est    <= E_SMPRE;
    end
    if (reset) est <= E_IDLE;
end

// memory ports
always_comb begin
    pr_a  = 8'd0;
    s1_a  = 14'd0;
    s1_we = 1'b0;
    s1_wd = 8'd0;
    t2_a  = {2'b00, m == 2'd2, r2_aq};
    t2_we = 1'b0;
    t2_wd = 8'd0;
    sp_a  = {sn, 2'd0};
    oa_a  = 8'd0;
    oa_we = 1'b0;
    oa_wd = 8'd0;
    ob_a  = 8'd0;
    ob_we = 1'b0;
    ob_wd = 8'd0;
    ca_a  = {sy[0], gp};
    ca_we = 1'b0;
    ca_wd = {2'b00, pen_c};
    v1_a  = SLOPE;
    case (est)
        E_SMPRE: pr_a = 8'd0;
        E_SMA: begin
            v1_a = SLOPE + {6'd0, slope_a};
            s1_a = 14'h1000 + {6'd0, m, sram_a};
            t2_a = {2'b00, m == 2'd2, r2_a};
        end
        E_SMB: begin
            pr_a  = {3'd0, si + 5'd1};
            v1_a  = SLOPE + {6'd0, slope_a};
            s1_a  = 14'h1000 + {6'd0, m, sram_aq};
            s1_we = g_b || g_d;
            s1_wd = {4'd0, g_b ? romnib : dval};
            t2_we = r2_we && m != 2'd0;
            t2_wd = {4'd0, r2_wd};
        end
        E_SP0: sp_a = {sn, 2'd0};
        E_SP1: sp_a = {sn, 2'd1};
        E_SPT: sp_a = s_hit ? {sn, 2'd2} : {sn + 8'd1, 2'd0};
        E_SP3: sp_a = {sn, 2'd3};
        E_SPD: sp_a = {sn + 8'd1, 2'd0};
        default: ;
    endcase
    if (est == E_SPD) begin
        v1_a = OBJ0 + {2'd0, s_rom};
        if (dj != 5'd0) begin
            oa_a  = x_hi[7:0];
            oa_wd = {4'd0, v1_q[7:4]};
            oa_we = !x_hi[8] && v1_q[7:4] != 4'h0 && v1_q[7:4] != 4'hF;
            ob_a  = x_lo[7:0];
            ob_wd = {4'd0, v1_q[3:0]};
            ob_we = !x_lo[8] && v1_q[3:0] != 4'h0 && v1_q[3:0] != 4'hF;
        end
    end
    if (est == E_GEN) begin
        case (kk)
            2'd0: begin
                s1_a = {3'd0, tram_a(th[0], g_tv[0])};
                v1_a = TREE + {6'd0, tram_a(th[2], g_tv[2])};
            end
            2'd1: begin
                s1_a = 14'h0800 + {3'd0, tram_a(thp[1], g_tv[1])};
                v1_a = TREE + 17'h01000 + {4'd0, trom_a(v1_q, thp[2], g_tv[2])};
            end
            2'd2: ob_a = gp;
            2'd3: begin
                ob_a  = gp;
                ca_we = g_fet;
                oa_a  = gp;
                oa_we = g_fet;
            end
        endcase
    end
end

assign col_flags = cflag;

/////////////////////////////  Display: text layer, pens, colour RAM  /////////////////////////////

wire [8:0] dl    = vcnt - 9'd1;                 // line shown (computed during the previous line)
wire       dline = vcnt != 9'd0 && vcnt <= 9'd256;
wire [7:0] dx    = hcnt[7:0];
logic [3:0] dc;
logic [7:0] tcode, tattr, ttile, lbpen;
logic       tpend, tgot;
logic [7:0] attrib;
logic [7:0] treg [4];
logic [5:0] pen_q;
logic       vis_q, hb_q, vb_q, hs_q, vs_q, hs_q2, vs_q2, hs_q3, vs_q3;

// store port 0: k 0 = text layer ROM, k 1 / 2 = generator tile ROMs
always_comb begin
    v0_a = OBJ1 + {5'd0, tcode, dl[2:0], dx[2]};
    if (est == E_GEN && kk == 2'd1) v0_a = TILES + {4'd0, trom_a(s1_q, thp[0], g_tv[0])};
    if (est == E_GEN && kk == 2'd2) v0_a = TILES + 17'h02000 + {4'd0, trom_a(s1_q, thp[1], g_tv[1])};
    vr_a = {dl[7:3], dx[7:3], dc != 4'd0};
    cb_a = {dl[0], dx};
    pal_a = fb_dout[5:0];
end

// REF-APPROX-20261203 begin: the attribute latch and the four shift registers start each frame at 0 (line 0, pixel
// 0) and carry from one line's pixel 255 to the next line's pixel 0, as the reference model's frame loop does; the
// real board's clearing / hblank behaviour is not known (no schematic)
wire       tfirst_px = dx == 8'd0 && dl == 9'd0;
// REF-APPROX-20261203 end
wire [7:0] attr_in   = tfirst_px ? 8'd0 : attrib;
wire [7:0] a_new     = (!tattr[4] && dx[2]) ? tattr : attr_in;
logic [7:0] reg_n [4];
always_comb for (int j = 0; j < 4; j++) reg_n[j] = (tfirst_px ? 8'd0 : treg[j]);
wire [4:0] tsum      = {1'b0, dx[3:0]} + {1'b0, a_new[3:0]};
wire [7:0] rv        = (tsum[3:2] == dx[3:2]) ? ttile : reg_n[tsum[3:2]];
wire       c0        = rv[3 - tsum[1:0]];
wire       c1        = rv[7 - tsum[1:0]];
wire [3:0] tcol      = {a_new[7:6], c1, c0};

function automatic [7:0] ctab(input logic [2:0] v);
    case (v)
        3'd0: ctab = 8'd0;
        3'd1: ctab = 8'd7;
        3'd2: ctab = 8'd18;
        3'd3: ctab = 8'd31;
        3'd4: ctab = 8'd58;
        3'd5: ctab = 8'd88;
        3'd6: ctab = 8'd146;
        default: ctab = 8'd255;
    endcase
endfunction

wire [8:0] hs_start = 9'd280 + {{5{h_adj[3]}}, h_adj};
wire [8:0] vl       = (vcnt < 9'd33) ? vcnt + 9'd262 : vcnt;
wire [8:0] vs_start = 9'd259 + {{5{v_adj[3]}}, v_adj};

always_ff @(posedge clk) begin
    dc <= pix_ce ? 4'd0 : (dc == 4'd15 ? dc : dc + 4'd1);
    if (dc == 4'd1) tcode <= vr_q;
    if (dc == 4'd2) begin
        tattr <= vr_q;
        lbpen <= cb_q;
    end
    tpend <= 1'b0;
    if (pix_ce) tgot <= 1'b0;
    else if (dc >= 4'd2 && kk == 2'd0 && !tgot) begin
        tpend <= 1'b1;
        tgot  <= 1'b1;
    end
    if (tpend) ttile <= v0_q;

    if (reset) begin
        video_r      <= 8'd0;
        video_g      <= 8'd0;
        video_b      <= 8'd0;
        video_hs     <= 1'b0;
        video_vs     <= 1'b0;
        video_hblank <= 1'b1;
        video_vblank <= 1'b1;
        vis_q        <= 1'b0;
        pen_q        <= 6'd0;
    end else if (pix_ce) begin
        if (dline && hcnt < 9'd256) begin
            attrib <= a_new;
            for (int j = 0; j < 4; j++) treg[j] <= reg_n[j];
            treg[dx[3:2]] <= ttile;
            pen_q <= (tcol[2:0] != 3'b111) ? {2'b10, tcol} : lbpen[5:0];
        end else begin
            pen_q <= 6'd0;
        end
        vis_q <= dline && hcnt >= 9'd8 && hcnt < 9'd256 && dl >= 9'd32;
        hb_q  <= !(hcnt >= 9'd8 && hcnt < 9'd256);
        vb_q  <= !(dline && dl >= 9'd32);
        hs_q  <= hcnt >= hs_start && hcnt < hs_start + 9'd24;
        vs_q  <= vl >= vs_start && vl < vs_start + 9'd3;
        // the frame buffer returns pen and blanking two ce_pix later than pen_q / hb_q / vb_q: syncs follow
        hs_q2        <= hs_q;
        vs_q2        <= vs_q;
        hs_q3        <= hs_q2;
        vs_q3        <= vs_q2;
        video_r      <= (!fb_ohbl && !fb_ovbl) ? ctab(pal_lo[2:0]) : 8'd0;
        video_g      <= (!fb_ohbl && !fb_ovbl) ? ctab(pal_lo[5:3]) : 8'd0;
        video_b      <= (!fb_ohbl && !fb_ovbl) ? ctab({pal_hi[0], pal_lo[7:6]}) : 8'd0;
        video_hblank <= fb_ohbl;
        video_vblank <= fb_ovbl;
        video_hs     <= hs_q3;
        video_vs     <= vs_q3;
    end
end

assign fb_din = {2'b00, pen_q};
assign fb_hbl = hb_q;
assign fb_vbl = vb_q;

wire unused_video = &{1'b0, cb_q[7:6], pal_hi[7:1], hc[0] & 9'd0, vis_q, fb_dout[7:6]};

endmodule
