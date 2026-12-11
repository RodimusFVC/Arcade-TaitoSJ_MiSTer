//============================================================================
//  roundup_sound - Round-Up / The Pit board family sound section: sound Z80 map, sound command latch (generic 8-bit
//  latch, read through AY #1 port A, cleared by an I/O write to 00), line 256 interrupt, AY-3-8910 bus
//  Copyright (C) 2026 Rodimus
//  Based on MAME roundup.cpp (Zsolt Vasvari, BSD-3-Clause)
//============================================================================

module roundup_sound
(
    input  logic        clk,
    input  logic        rst,
    input  logic        cen_p,              // sound Z80 2.5 MHz phases (stopped while paused)
    input  logic        cen_n,
    input  logic        irq_set,            // start of line 256

    output chip_pool_pkg::z80pa_i_t z_i,
    input  chip_pool_pkg::z80pa_o_t z_o,

    input  logic  [7:0] win_base,           // ROM window 1 (audiocpu 0000-1FFF)
    input  logic  [7:0] win_size,
    output logic [16:0] rom_a,
    input  logic  [7:0] rom_d,

    output logic  [9:0] ram_a,              // RAM pool block 6, port A (3800-3BFF)
    output logic  [7:0] ram_wd,
    output logic        ram_we,
    input  logic  [7:0] ram_q,

    output logic  [1:0] ay_bdir,            // [0] AY #1 (8E / 8F) [1] AY #2 (8C / 8D)
    output logic  [1:0] ay_bc1,
    output logic  [7:0] ay_din,
    input  logic  [1:0][7:0] ay_dout,

    input  logic        latch_wr,           // main CPU B800
    input  logic  [7:0] main_wd,
    output logic  [7:0] latch_q             // AY #1 port A input
);

logic [7:0] rdata_q;
logic       irq;

wire z_mem  = ~z_o.mreq_n;
wire z_rdc  = z_mem & ~z_o.rd_n;
wire z_wrc  = z_mem & ~z_o.wr_n;
wire z_io   = z_o.m1_n & ~z_o.iorq_n;
wire z_iow  = z_io & ~z_o.wr_n;
wire z_ior  = z_io & ~z_o.rd_n;
wire z_inta = ~z_o.m1_n & ~z_o.iorq_n & irq;

logic z_wrc_q, z_iow_q;
wire  z_wstb = z_wrc && !z_wrc_q;
wire  z_istb = z_iow && !z_iow_q;
wire [15:0] a = z_o.a;

always_ff @(posedge clk) begin
    if (rst) begin
        z_wrc_q <= 1'b0;
        z_iow_q <= 1'b0;
    end else begin
        z_wrc_q <= z_wrc;
        z_iow_q <= z_iow;
    end
end

wire a_rom = a[15:13] == 3'b000;                    // 0000-1FFF
wire a_ram = a[15:10] == 6'b001110;                 // 3800-3BFF
wire p_ay1 = a[7:1] == 7'b1000111;                  // 8E / 8F
wire p_ay2 = a[7:1] == 7'b1000110;                  // 8C / 8D

assign rom_a  = {win_base[4:0], 12'd0} + {4'd0, a[12:0]};
assign ram_a  = a[9:0];
assign ram_wd = z_o.dout;
assign ram_we = z_wstb && a_ram;
assign ay_din = z_o.dout;

// AY bus: even port = address latch (bdir 1, bc1 1), odd port = data write (bdir 1, bc1 0) / read (bdir 0, bc1 1)
always_comb begin
    ay_bdir = 2'b00;
    ay_bc1  = 2'b00;
    if (p_ay1) begin
        ay_bdir[0] = z_iow;
        ay_bc1[0]  = (z_iow && !a[0]) || (z_ior && a[0]);
    end
    if (p_ay2) begin
        ay_bdir[1] = z_iow;
        ay_bc1[1]  = (z_iow && !a[0]) || (z_ior && a[0]);
    end
end

/////////////////////////////  Read data  /////////////////////////////

logic [1:0] rsel;
logic [7:0] rconst;
logic       rrom_ok;

always_ff @(posedge clk) begin
    rsel    <= 2'd0;
    rconst  <= 8'h00;
    rrom_ok <= {7'd0, a[12]} < win_size;
    if (z_io) begin
        if (p_ay1 && a[0]) rconst <= ay_dout[0];
        if (p_ay2 && a[0]) rconst <= ay_dout[1];
    end else if (a_rom) rsel <= 2'd1;
    else if (a_ram) rsel <= 2'd2;
end

always_ff @(posedge clk) begin
    case (rsel)
        2'd1:    rdata_q <= rrom_ok ? rom_d : 8'h00;
        2'd2:    rdata_q <= ram_q;
        default: rdata_q <= rconst;
    endcase
end

/////////////////////////////  Latch, interrupt  /////////////////////////////

always_ff @(posedge clk) begin
    if (rst) begin
        latch_q <= 8'h00;
        irq     <= 1'b0;
    end else begin
        if (z_istb && a[7:0] == 8'h00) latch_q <= 8'h00;
        if (latch_wr) latch_q <= main_wd;
        if (irq_set) irq <= 1'b1;
        if (z_inta) irq <= 1'b0;
    end
end

always_comb begin
    z_i         = '0;
    z_i.reset_n = ~rst;
    z_i.cen_p   = cen_p;
    z_i.cen_n   = cen_n;
    z_i.wait_n  = 1'b1;
    z_i.int_n   = ~irq;
    z_i.nmi_n   = 1'b1;
    z_i.busrq_n = 1'b1;
    z_i.di      = z_inta ? 8'hFF : rdata_q;
end

wire unused_sound = &{1'b0, z_o.rfsh_n, z_o.busak_n, z_o.inte, win_base[7:5], z_rdc};

endmodule
