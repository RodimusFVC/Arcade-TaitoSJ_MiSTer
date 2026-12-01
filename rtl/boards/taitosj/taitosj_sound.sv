//============================================================================
//  taitosj_sound - Taito SJ game board sound section: sound Z80 map, command latch and semaphores (74LS74 IC42), NMI
//  mergers, periodic IRQ, AY-3-8910 IC51 / IC49 / IC50 bus, IN4 bits 7-4 from IC49 port A
//  Copyright (C) 2026 Rodimus
//  Based on MAME taitosj.cpp (Nicola Salmoria, BSD-3-Clause)
//============================================================================

module taitosj_sound
(
    input  logic        clk,
    input  logic        rst,
    input  logic        cen_p,              // sound Z80 3 MHz phases (stopped while paused)
    input  logic        cen_n,
    input  logic        irq_tick,           // periodic IRQ, 12 MHz / 327680

    output chip_pool_pkg::z80pa_i_t z_i,
    input  chip_pool_pkg::z80pa_o_t z_o,

    input  logic  [7:0] win_base,           // ROM window 3 (audiocpu 0000-3FFF)
    input  logic  [7:0] win_size,
    output logic [16:0] rom_a,
    input  logic  [7:0] rom_d,

    output logic  [9:0] ram_a,              // RAM pool block 6, port A
    output logic  [7:0] ram_wd,
    output logic        ram_we,
    input  logic  [7:0] ram_q,

    output logic  [2:0] ay_bdir,            // [0] IC51 [1] IC49 [2] IC50
    output logic  [2:0] ay_bc1,
    output logic  [7:0] ay_din,
    input  logic  [2:0][7:0] ay_dout,

    input  logic        latch_wr,           // main CPU D50B
    input  logic        sem_wr,             // main CPU D50C
    input  logic  [7:0] main_wd,

    input  logic        in4_wr,             // IC49 port A write (the chip's port strobe)
    input  logic  [3:0] in4_v,              //   bits 7-4 of the value sent
    input  logic        nmi_mask,           // IC50 port B bit 0 as last sent (0 = sound NMI enabled)
    output logic  [3:0] in4_hi              // IN4 bits 7-4
);

logic [7:0] rdata_q;
logic       irq, latch_flag, sem2;
wire        nmi_en = ~nmi_mask;
logic [7:0] latch_data;

wire z_mem  = ~z_o.mreq_n;
wire z_rdc  = z_mem & ~z_o.rd_n;
wire z_wrc  = z_mem & ~z_o.wr_n;
wire z_inta = ~z_o.m1_n & ~z_o.iorq_n & irq;    // T80pa: IORQ can be low in the first M1 after power-on
wire z_ior  = z_o.m1_n & ~z_o.iorq_n & ~z_o.rd_n;

logic        z_rdc_q, z_wrc_q;
logic [15:0] z_rd_addr;
wire         z_wstb = z_wrc && !z_wrc_q;
wire         z_rend = z_rdc_q && !z_rdc;
wire  [15:0] a      = z_o.a;

always_ff @(posedge clk) begin
    if (rst) begin
        z_rdc_q <= 1'b0;
        z_wrc_q <= 1'b0;
    end else begin
        z_rdc_q <= z_rdc;
        z_wrc_q <= z_wrc;
        if (z_rdc && !z_rdc_q) z_rd_addr <= a;
    end
end

wire a_rom   = a[15:14] == 2'b00;
wire a_ram   = a[15:10] == 6'b010000;
wire a_ay    = a[15:11] == 5'b01001;
wire a_latch = a[15:11] == 5'b01010;

// AY select: 4800-4801 IC51, 4802-4803 IC49 (mirror 07F8), 4804-4807 IC50 (mirror 07FA)
wire [2:0] ay_sel = !a_ay ? 3'b000 : a[2] ? 3'b100 : a[1] ? 3'b010 : 3'b001;

assign rom_a  = {win_base[4:0], 12'd0} + {3'd0, a[13:0]};
assign ram_a  = a[9:0];
assign ram_wd = z_o.dout;
assign ram_we = z_wstb && a_ram;
assign ay_din = z_o.dout;

always_comb begin
    for (int k = 0; k < 3; k++) begin
        ay_bdir[k] = ay_sel[k] && z_wrc;
        ay_bc1[k]  = ay_sel[k] && ((z_wrc && !a[0]) || (z_rdc && a[0]));
    end
end

/////////////////////////////  Read data  /////////////////////////////

logic [1:0] rsel;
logic [7:0] rconst;
logic       rrom_ok;

always_ff @(posedge clk) begin
    rsel    <= 2'd0;
    rconst  <= 8'h00;
    rrom_ok <= {4'd0, a[15:12]} < win_size;
    if (a_rom) rsel <= 2'd1;
    else if (a_ram) rsel <= 2'd2;
    else if (a_ay && a[0]) rconst <= ay_dout[a[2] ? 2 : a[1] ? 1 : 0];
    else if (a_latch) begin
        case (a[1:0])
            2'd0: rconst <= latch_data;
            2'd1: rconst <= {4'd0, latch_flag, sem2, 2'b11};
            default: ;
        endcase
    end
end

always_ff @(posedge clk) begin
    case (rsel)
        2'd1:    rdata_q <= rrom_ok ? rom_d : 8'h00;
        2'd2:    rdata_q <= ram_q;
        default: rdata_q <= rconst;
    endcase
end

/////////////////////////////  Latch, semaphores, interrupts  /////////////////////////////

always_ff @(posedge clk) begin
    if (rst) begin
        latch_data <= 8'hFF;
        latch_flag <= 1'b0;
        sem2       <= 1'b0;
        irq        <= 1'b0;
    end else begin
        if (z_rend && z_rd_addr[15:11] == 5'b01010 && z_rd_addr[1:0] == 2'd0) latch_flag <= 1'b0;
        if (z_wstb && a_latch && a[1:0] == 2'd0) latch_data <= {1'b0, latch_data[6:0]};
        if (z_wstb && a_latch && a[1:0] == 2'd1) sem2 <= 1'b0;
        if (latch_wr) begin
            latch_data <= main_wd;
            latch_flag <= 1'b1;
        end
        if (sem_wr) sem2 <= main_wd[0];
        if (irq_tick) irq <= 1'b1;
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
    z_i.nmi_n   = ~((latch_flag & nmi_en) | sem2);
    z_i.busrq_n = 1'b1;
    z_i.di      = z_inta ? 8'hFF : z_ior ? 8'h00 : rdata_q;
end

/////////////////////////////  AY port outputs  /////////////////////////////

// IN4 bits 7-4 hold the last IC49 port A write; reset clears them after the chip's own reset write
always_ff @(posedge clk) begin
    if (rst)         in4_hi <= 4'd0;
    else if (in4_wr) in4_hi <= in4_v;
end

wire unused_sound = &{1'b0, z_o.rfsh_n, z_o.busak_n, z_o.inte, win_base[7:5], z_rd_addr[10:2]};

endmodule
