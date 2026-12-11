//============================================================================
//  roundup_main - Round-Up / The Pit board family: main Z80 memory map (every machine config of roundup.cpp),
//  LS259 IC42 output latch, input multiplexer (LS157 x2), watchdog, sound command latch, vblank NMI and the Romar
//  Triv question ROM reader (DDR3 byte port)
//  Copyright (C) 2026 Rodimus
//  Based on MAME roundup.cpp (Zsolt Vasvari, BSD-3-Clause)
//============================================================================

module roundup_main
(
    input  logic        clk,
    input  logic        rst,                // board reset: core reset or watchdog
    input  logic        cen_p,              // main Z80 3.072 MHz phases (stopped while paused)
    input  logic        cen_n,
    input  logic        frz,                // paused: watchdog holds

    input  logic  [2:0] cfg,                // 0 roundup 1 thepit 2 desertdn 3 intrepid 4 dockmanb 5 theportr 6 suprmous 7 rtriv
    input  logic [127:0] game_cfg,          // ROM window 0 (maincpu 0000-7FFF): byte 0 base page, byte 1 size in 4 KB pages
    input  logic [63:0] in_ports,           // IN0 IN1 DSW IN2 (byte 0 = IN0)

    output chip_pool_pkg::z80pa_i_t z_i,
    input  chip_pool_pkg::z80pa_o_t z_o,

    output logic [16:0] rom_a,
    input  logic  [7:0] rom_d,

    output logic [10:0] ram_a,              // RAM pool port A offset: block 0 work RAM, 1 video + colour RAM, 2 9800-98FF
    output logic  [7:0] ram_wd,
    output logic  [2:0] ram_we,             // [0] block 0 [1] block 1 [2] block 2
    input  logic [2:0][7:0] ram_q,

    output logic [24:0] q_addr,             // Romar Triv question byte (index-0 byte address, DDR3)
    output logic        q_en,
    input  logic  [7:0] q_d,
    input  logic        q_rdy,

    input  logic        vbl_start,          // one clock at the start of line 240
    output logic  [7:0] latch,              // LS259 IC42 Q7-Q0
    output logic        snd_wr,             // B800 write
    output logic  [7:0] snd_wd,
    output logic        wd_fire             // one clock: watchdog expired
);

localparam logic [27:0] WD_CLKS = 28'd144000000;    // watchdog: 3 s from the last B800 read

wire m_thepit = cfg <= 3'd2;                // thepit_main_map (roundup / thepit / desertdn)
wire m_dmb    = cfg == 3'd4 || cfg == 3'd5; // dockmanb_main_map (theportr adds 4000-47FF RAM)
wire m_portr  = cfg == 3'd5;
wire m_rtriv  = cfg == 3'd7;
wire lock_on  = cfg != 3'd1;                // thepit: Q2 (LOCK OUT) not connected

logic  [7:0] rdata_q;
logic        nmi_line;
logic        wd_arm;
logic [27:0] wd_cnt;

/////////////////////////////  Bus  /////////////////////////////

wire z_mem  = ~z_o.mreq_n;
wire z_rdc  = z_mem & ~z_o.rd_n;
wire z_wrc  = z_mem & ~z_o.wr_n;
wire z_ior  = z_o.m1_n & ~z_o.iorq_n & ~z_o.rd_n;

logic z_rdc_q, z_wrc_q;
wire  z_wstb = z_wrc && !z_wrc_q;
wire  z_rstb = z_rdc && !z_rdc_q;
wire [15:0] a = z_o.a;

always_ff @(posedge clk) begin
    if (rst) begin
        z_rdc_q <= 1'b0;
        z_wrc_q <= 1'b0;
    end else begin
        z_rdc_q <= z_rdc;
        z_wrc_q <= z_wrc;
    end
end

/////////////////////////////  Address decode  /////////////////////////////

wire a_rom   = !a[15] && !(m_portr && a[15:11] == 5'b01000) && !(m_rtriv && a[15:12] == 4'h4);
wire a_quest = m_rtriv && a[15:12] == 4'h4;                                  // 4000-4FFF question_r
wire a_wram  = m_portr ? (a[15:11] == 5'b01000) : (a[15:11] == 5'b10000);   // 8000-87FF (theportr 4000-47FF)
wire a_c88   = a[15:10] == 6'b100010;                                        // 8800-8BFF
wire a_c8c   = a[15:10] == 6'b100011;                                        // 8C00-8FFF
wire a_v90   = a[15:10] == 6'b100100;                                        // 9000-93FF
wire a_v94   = a[15:10] == 6'b100101;                                        // 9400-97FF
wire a_cram  = m_thepit ? (a_c88 || a_c8c) : m_dmb ? a_c88 : (a_c8c || a_v94);
wire a_vram  = a_v90 || (m_thepit && a_v94);
wire a_attr  = a[15:11] == 5'b10011 && a[7:6] == 2'b00;                     // 9800-983F, mirror 0700
wire a_spr   = a[15:8] == 8'h98 && a[7:6] != 2'b00;                          // 9840-98FF (sprites 9840-985F, RAM)
wire a_in0   = a == 16'hA000;
wire a_in1   = a == 16'hA800;
wire a_dsw   = a == 16'hB000;
wire a_ltch  = a[15:3] == 13'h1600;                                          // B000-B007 (LS259, D0)
wire a_wd    = a == 16'hB800;                                                // watchdog read, sound command write

assign rom_a  = {game_cfg[4:0], 12'd0} + {2'd0, a[14:0]};
wire   rom_ok = {5'd0, a[14:12]} < game_cfg[15:8];

always_comb begin
    ram_a  = 11'd0;
    ram_we = 3'd0;
    ram_wd = z_o.dout;
    if (a_wram) begin
        ram_a     = a[10:0];
        ram_we[0] = z_wstb;
    end else if (a_vram || a_cram) begin
        ram_a     = {a_cram, a[9:0]};
        ram_we[1] = z_wstb;
    end else if (a_attr || a_spr) begin
        ram_a     = {3'd0, a[7:0]};
        ram_we[2] = z_wstb;
    end
end

/////////////////////////////  Inputs  /////////////////////////////

wire [7:0] in0 = in_ports[7:0], in1 = in_ports[15:8], dsw = in_ports[23:16], in2 = in_ports[31:24];
wire [7:0] r_in0 = ~(latch[6] ? in2 : in0);                                  // LS157 x2, select = Q6, inverted
wire [7:0] r_in1 = {in1[7:1], in1[0] & (latch[2] | ~lock_on)};              // coin 1 locked out while Q2 = 0

/////////////////////////////  Romar Triv question ROM  /////////////////////////////

logic [15:0][3:0] remap;
logic [2:0]  q_rom;
logic [14:0] q_hi;                  // address bits 14-11 and 10
wire  [11:0] qo   = a[11:0];
wire  [3:0]  rmp  = remap[qo[3:0]];
wire  [17:0] q_real = {q_rom, 15'd0} | {3'd0, q_hi} | {8'd0, qo[9:4], 4'd0} | {14'd0, rmp};

always_ff @(posedge clk) begin
    if (rst) begin
        q_rom <= 3'd0;
        q_hi  <= 15'd0;
        remap <= '0;
    end else if (z_rstb && a_quest) begin
        if (qo[11:10] == 2'b10) remap[qo[3:0]] <= qo[7:4] ^ 4'hF;
        if (qo[11:10] == 2'b01) begin
            q_rom <= qo[6:4];
            q_hi  <= {qo[3:0], qo[7], 10'd0};
        end
    end
end

wire        q_dat  = a_quest && qo[11:10] == 2'b11;
logic [17:0] q_hold;

always_ff @(posedge clk) if (q_dat) q_hold <= q_real;

assign q_addr = 25'h0040000 + {7'd0, q_dat ? q_real : q_hold};
assign q_en   = m_rtriv;
wire   q_wait = q_dat && z_rdc && !q_rdy;

/////////////////////////////  Read data  /////////////////////////////

logic [2:0] rsel;
logic [7:0] rconst;
logic [1:0] rram;
logic       rrom_ok;

localparam [2:0] R_CONST = 3'd0, R_ROM = 3'd1, R_RAM = 3'd2, R_Q = 3'd3;

always_ff @(posedge clk) begin
    rsel    <= R_CONST;
    rconst  <= 8'h00;
    rram    <= 2'd0;
    rrom_ok <= rom_ok;
    if (a_quest) begin
        if (qo[11:10] == 2'b11) rsel <= R_Q;
    end else if (a_rom) begin
        rsel <= R_ROM;
    end else if (a_wram) begin
        rsel <= R_RAM; rram <= 2'd0;
    end else if (a_vram || a_cram) begin
        rsel <= R_RAM; rram <= 2'd1;
    end else if (a_attr || a_spr) begin
        rsel <= R_RAM; rram <= 2'd2;
    end else if (a_in0) begin
        rconst <= r_in0;
    end else if (a_in1) begin
        rconst <= r_in1;
    end else if (a_dsw) begin
        rconst <= dsw;
    end
end

always_ff @(posedge clk) begin
    case (rsel)
        R_ROM:   rdata_q <= rrom_ok ? rom_d : 8'h00;
        R_RAM:   rdata_q <= ram_q[rram];
        R_Q:     rdata_q <= q_d;
        default: rdata_q <= rconst;
    endcase
end

always_comb begin
    z_i         = '0;
    z_i.reset_n = ~rst;
    z_i.cen_p   = cen_p;
    z_i.cen_n   = cen_n;
    z_i.wait_n  = ~q_wait;
    z_i.int_n   = 1'b1;
    z_i.nmi_n   = ~nmi_line;
    z_i.busrq_n = 1'b1;
    z_i.di      = z_ior ? 8'h00 : rdata_q;
end

/////////////////////////////  Latch, sound command, NMI, watchdog  /////////////////////////////

always_ff @(posedge clk) begin
    snd_wr  <= 1'b0;
    wd_fire <= 1'b0;
    if (rst) begin
        latch    <= 8'h00;
        nmi_line <= 1'b0;
        wd_arm   <= 1'b0;
        wd_cnt   <= 28'd0;
    end else begin
        if (z_wstb && a_ltch) latch[a[2:0]] <= z_o.dout[0];
        if (z_wstb && a_wd) snd_wr <= 1'b1;
        if (vbl_start && latch[0]) nmi_line <= 1'b1;
        if (!latch[0]) nmi_line <= 1'b0;
        if (z_rstb && a_wd) begin
            wd_arm <= 1'b1;
            wd_cnt <= WD_CLKS;
        end else if (wd_arm && !frz) begin
            if (wd_cnt == 28'd1) wd_fire <= 1'b1;
            wd_cnt <= wd_cnt - 28'd1;
        end
    end
end

assign snd_wd = z_o.dout;

wire unused_main = &{1'b0, z_o.rfsh_n, z_o.busak_n, z_o.inte, game_cfg[127:16], game_cfg[7:5], a_rom & 1'b0};

endmodule
