//============================================================================
//  crt_flip_ddr - CRT Flip frame buffer in DDR3, for boards that generate their picture in raster order and cannot
//  render a line out of order (each line's state comes from the previous line)
//  Copyright (C) 2026 Rodimus
//
//  Behaviour = master rtl/video/crt_flip_fb.sv (from Universal's Lady Bug board): two W x H pen buffers, the visible
//  area written in raster order into one and the other read mirrored (rx = W-1-x, ry = H-1-y), so with en the output
//  is the previous frame turned 180 degrees; with en low dout is din. Pen, hblank and vblank leave one ce_pix register
//  later in both cases. The visible area starts at the first pixel after hblank / vblank. Put it on the pen code before
//  the palette.
//  Backend: DDR3 through ddr_rom's RAM write port (RAM_WR = 1) and row read port, at index-0 byte address BASE + buffer
//  x 64 KB + line x 256 + byte. Two small line buffers hide the latency:
//    write  the visible line is collected (2 lines of 256 bytes) and flushed as 8-byte single-beat writes during the
//           next line (the last line's flush ends before the vblank fetch starts: DDR3 keeps write -> read order only
//           for writes already issued)
//    read   during visible line y the mirrored source of line y + 1 (line H-2-y of the other buffer) is fetched into
//           the other half of a 2-line buffer (64-bit words, INFL reads in flight); line 0's source (H-1) is fetched
//           at the start of vblank
//  urun counts lines that were shown before their fetch completed (or whose fetch was still running when the next
//  one was due) and lines whose flush had not finished when the next line completed; fetch_max is the longest line
//  fetch in clocks (both for the simulation harness; 0 underruns is the requirement). Nothing is fetched, flushed or
//  counted before the first vblank after reset (the blanking inputs are only known from then; that frame has no
//  previous frame to show).
//============================================================================

module crt_flip_ddr #(
    parameter int          W    = 248,
    parameter int          H    = 224,
    parameter logic [24:0] BASE = 25'h0100000,
    parameter int          INFL = 4             // row reads in flight (ddr_rom ROW_INFL / ddr_arb G_INFL >= INFL)
)
(
    input  logic        clk,
    input  logic        reset,
    input  logic        ce_pix,
    input  logic        en,
    input  logic  [7:0] din,
    input  logic        in_hbl,
    input  logic        in_vbl,
    output logic  [7:0] dout    = 8'd0,
    output logic        out_hbl = 1'b1,         // power up blank, as hbl_q / vbl_q
    output logic        out_vbl = 1'b1,

    output logic        ram_we,             // ddr_rom RAM write port (pulse while ram_wbusy is low)
    output logic [24:0] ram_addr,
    output logic [63:0] ram_din,
    output logic  [7:0] ram_be,
    input  logic        ram_wbusy,
    output logic        row_req,            // ddr_rom row read port (pulse; up to INFL reads in flight)
    output logic [24:0] row_addr,
    input  logic [63:0] row_q,
    input  logic        row_rdy,

    output logic [15:0] urun,
    output logic [11:0] fetch_max
);

localparam int NW = (W + 7) / 8;            // 8-byte words per line

/////////////////////////////  Raster position (as crt_flip_fb)  /////////////////////////////

logic [7:0] d_q;
logic       hbl_q = 1'b1, vbl_q = 1'b1;
logic [7:0] x_q, y_q;
logic       first_line = 1'b1;
logic       wbuf = 1'b0;

logic armed = 1'b0;                                         // set at the first vblank after reset (blanking known)
wire line_go  = armed && ce_pix && !in_vbl && !in_hbl && hbl_q;     // first pixel of a visible line
wire line_end = armed && ce_pix && in_hbl && !hbl_q && !vbl_q;      // first blank pixel after a visible line
wire vbl_go   = ce_pix && in_vbl && !vbl_q;
wire [7:0] y_new = first_line ? 8'd0 : y_q + 8'd1;

always_ff @(posedge clk) begin
    if (reset) armed <= 1'b0;
    else if (vbl_go) armed <= 1'b1;
    if (ce_pix) begin
        d_q <= din; hbl_q <= in_hbl; vbl_q <= in_vbl;
        if (in_vbl && !vbl_q) wbuf <= ~wbuf;
        if (in_vbl) first_line <= 1'b1;
        else if (!in_hbl) begin
            if (hbl_q) begin
                x_q        <= 8'd0;
                y_q        <= y_new;
                first_line <= 1'b0;
            end
            else x_q <= x_q + 8'd1;
        end
    end
end

wire vis_q = !hbl_q && !vbl_q && {1'b0, x_q} < 9'(W) && {1'b0, y_q} < 9'(H);

logic ce_d = 1'b0;
always_ff @(posedge clk) ce_d <= ce_pix;

/////////////////////////////  Write side: line buffer -> DDR3  /////////////////////////////

logic [7:0] wb_q;
logic       fl_pend = 1'b0, fl_buf;
logic [7:0] fl_line;
logic [4:0] fl_w;
logic [3:0] fl_k;
logic [63:0] fl_d;
logic       fl_wait;

dpram_dc #(.widthad_a(9)) wb
(
    .clock_a(clk), .address_a({y_q[0], x_q}), .data_a(d_q), .wren_a(ce_d && vis_q && !reset), .q_a(),
    .clock_b(clk), .address_b({fl_line[0], fl_w, fl_k[2:0]}), .data_b(8'd0), .wren_b(1'b0), .q_b(wb_q)
);

always_ff @(posedge clk) begin
    ram_we <= 1'b0;
    if (reset) begin
        fl_pend <= 1'b0;
        fl_wait <= 1'b0;
    end else begin
        if (line_end && {1'b0, y_q} < 9'(H)) begin
            fl_pend <= 1'b1;
            fl_line <= y_q;
            fl_buf  <= wbuf;
            fl_w    <= 5'd0;
            fl_k    <= 4'd0;
            fl_wait <= 1'b0;
        end else if (fl_pend) begin
            if (!fl_wait) begin
                // byte k issued at step k (0-7), captured one step later; step 8 = word complete
                if (fl_k != 4'd0) fl_d[{fl_k[2:0] - 3'd1, 3'b000} +: 8] <= wb_q;
                fl_k <= fl_k + 4'd1;
                if (fl_k == 4'd8) fl_wait <= 1'b1;
            end else if (!ram_wbusy && !ram_we) begin
                ram_we   <= 1'b1;
                ram_addr <= BASE + {8'd0, fl_buf, fl_line, fl_w, 3'b000};
                ram_din  <= fl_d;
                ram_be   <= 8'hFF;
                fl_wait  <= 1'b0;
                fl_k     <= 4'd0;
                if (fl_w == 5'(NW - 1)) fl_pend <= 1'b0;
                else fl_w <= fl_w + 5'd1;
            end
        end
    end
end

/////////////////////////////  Read side: DDR3 -> 2-line buffer  /////////////////////////////

logic        f_on = 1'b0, f_zero = 1'b0;
logic  [7:0] f_n, f_src;
logic  [5:0] f_iw, f_rw;                    // words requested / received
logic  [2:0] f_out;                         // reads in flight
logic  [1:0] rdy = 2'b00;
logic  [7:0] rdy_n [2];
logic        rbuf = 1'b0;
logic [11:0] f_t;
logic        u_line;
logic [63:0] rb_q;
logic  [2:0] rsel_q;

wire [7:0] rx = 8'(W - 1) - x_q;

dpram_dc #(.widthad_a(6), .width_a(64)) rb
(
    .clock_a(clk), .address_a({f_n[0], f_rw[4:0]}), .data_a(row_q), .wren_a(f_on && row_rdy), .q_a(),
    .clock_b(clk), .address_b({y_q[0], rx[7:3]}), .data_b(64'd0), .wren_b(1'b0), .q_b(rb_q)
);

always_ff @(posedge clk) rsel_q <= rx[2:0];
wire [7:0] rb_byte = rb_q[{rsel_q, 3'b000} +: 8];

always_ff @(posedge clk) begin
    logic [15:0] urun_n;
    row_req <= 1'b0;
    urun_n   = urun;
    if (reset) begin
        f_on      <= 1'b0;
        f_zero    <= 1'b0;
        rdy       <= 2'b00;
        urun      <= 16'd0;
        fetch_max <= 12'd0;
        u_line    <= 1'b0;
    end else begin
        // line 0 waits for the last line's flush (DDR3 keeps the order of issued writes only)
        if (vbl_go) begin
            rbuf   <= wbuf;
            f_zero <= 1'b1;
        end
        if ((f_zero && !fl_pend && !vbl_go) || (line_go && {1'b0, y_new} < 9'(H - 1))) begin
            if (f_on) urun_n = urun_n + 16'd1;
            f_on  <= 1'b1;
            f_iw  <= 6'd0;
            f_rw  <= 6'd0;
            f_out <= 3'd0;
            f_t   <= 12'd0;
            if (line_go) begin
                f_n   <= y_new + 8'd1;
                f_src <= 8'(H - 2) - y_new;
                rdy[~y_new[0]] <= 1'b0;
            end else begin
                f_n    <= 8'd0;
                f_src  <= 8'(H - 1);
                f_zero <= 1'b0;
                rdy[0] <= 1'b0;
            end
        end else if (f_on) begin
            logic [2:0] out_n;
            out_n = f_out;
            if (f_t != 12'hFFF) f_t <= f_t + 12'd1;
            // up to INFL reads in flight, answered in order: each answer is one 64-bit buffer write
            if (f_iw != 6'(NW) && f_out < 3'(INFL) && !row_req) begin
                row_req  <= 1'b1;
                row_addr <= BASE + {8'd0, rbuf, f_src, f_iw[4:0], 3'b000};
                f_iw     <= f_iw + 6'd1;
                out_n    = out_n + 3'd1;
            end
            if (row_rdy) begin
                out_n = out_n - 3'd1;
                f_rw  <= f_rw + 6'd1;
                if (f_rw == 6'(NW - 1)) begin
                    f_on          <= 1'b0;
                    rdy[f_n[0]]   <= 1'b1;
                    rdy_n[f_n[0]] <= f_n;
                    if (f_t > fetch_max) fetch_max <= f_t;
                end
            end
            f_out <= out_n;
        end
        // a shown line whose data is not in place: counted once per line
        if (line_go) u_line <= 1'b0;
        else if (armed && ce_pix && en && vis_q && !u_line && !(rdy[y_q[0]] && rdy_n[y_q[0]] == y_q)) begin
            u_line <= 1'b1;
            urun_n = urun_n + 16'd1;
        end
        if (line_end && fl_pend) urun_n = urun_n + 16'd1;
        urun <= urun_n;
    end
end

/////////////////////////////  Output  /////////////////////////////

always_ff @(posedge clk) begin
    if (ce_pix) begin
        dout    <= (en && vis_q) ? rb_byte : d_q;
        out_hbl <= hbl_q;
        out_vbl <= vbl_q;
    end
end

endmodule
