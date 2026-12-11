//============================================================================
//  board_template.sv - TaitoSJ board template (NOT in files.qip, never compiled).
//  Copyright (C) 2026 Rodimus
//
//  Boards never instantiate a CPU, sound chip, ROM store or board RAM. Drive the pool ports. Copy this file to start a board.
//  Pools: rtl/taitosj_dispatcher.sv (chip_pool_pkg slots, Shared ROM blocks, Shared RAM pool rpool).
//  Boards go in rtl/boards/<board>/; replace the board's tie-off in the dispatcher.
//  Slots: z80pa_0 / z80pa_1 / z80pa_2 Z80, mc68705p3_0 MCU, ay_0 .. ay_3 AY-3-8910 (ay_0: port A / B pins read back;
//  ay_1 .. ay_3: tied-output mix, ch_val = separate channels), sn_0 / sn_1 SN76489A. Slot users: the dispatcher.
//  ROM: rom0 = packed store, main Z80 side (1 clock); rom1 = packed store, sound Z80 side (1 clock); rom2 = PROM block
//  (taitosj layer priority / roundup colour PROM); rom3 = graphics ROM block (video, 1 clock); ddr_byte_* = DDR3 copy of
//  index 0 (ROM_OFFCHIP regions; byte_rdy when ddr_byte_q is the byte at ddr_byte_addr). Store address = game_cfg window base + offset (tools/gen_mra.py: window k base page = byte 2k,
//  size in pages = byte 2k + 1; past the size reads 00). The 68705 program is loaded into mc68705p3_0 by the dispatcher.
//  RAM: pr_i / pr_o [8:0], block map above rpool in the dispatcher (block 1 = character + tilemap RAM 9000-CFFF).
//  Config: core_byte = per-set protection / init, game_flags2 [0] 68705 fitted, [1] Kick Start, [2] ROT180,
//  [3] IN4 bits 7-4 from the sound CPU. gear_btn = {P2 Btn 4-2, P1 Btn 4-2} (Kick Start gear switch).
//  CRT Flip is mandatory: crt_flip mirrors the picture 180 degrees inside the board (HDMI follows).
//============================================================================

module board_template
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    output logic        ce_pix,

    input  logic  [7:0] core_byte,
    input  logic  [7:0] game_flags2,
    input  logic [127:0] game_cfg,

    input  logic [63:0] in_ports,
    input  logic  [5:0] gear_btn,

    output chip_pool_pkg::z80pa_i_t     z80pa_0_i,
    input  chip_pool_pkg::z80pa_o_t     z80pa_0_o,
    output chip_pool_pkg::z80pa_i_t     z80pa_1_i,
    input  chip_pool_pkg::z80pa_o_t     z80pa_1_o,
    output chip_pool_pkg::z80pa_i_t     z80pa_2_i,
    input  chip_pool_pkg::z80pa_o_t     z80pa_2_o,
    output chip_pool_pkg::mc68705p3_i_t mc68705p3_0_i,
    input  chip_pool_pkg::mc68705p3_o_t mc68705p3_0_o,
    output chip_pool_pkg::ay8910_i_t    ay_0_i,
    input  chip_pool_pkg::ay8910_o_t    ay_0_o,
    output chip_pool_pkg::ay8910_i_t    ay_1_i,
    input  chip_pool_pkg::ay8910_o_t    ay_1_o,
    output chip_pool_pkg::ay8910_i_t    ay_2_i,
    input  chip_pool_pkg::ay8910_o_t    ay_2_o,
    output chip_pool_pkg::ay8910_i_t    ay_3_i,
    input  chip_pool_pkg::ay8910_o_t    ay_3_o,
    output chip_pool_pkg::sn76489_i_t   sn_0_i,
    input  chip_pool_pkg::sn76489_o_t   sn_0_o,
    output chip_pool_pkg::sn76489_i_t   sn_1_i,
    input  chip_pool_pkg::sn76489_o_t   sn_1_o,

    output logic [16:0] rom0_a,
    input  logic  [7:0] rom0_d,
    output logic [16:0] rom1_a,
    input  logic  [7:0] rom1_d,
    output logic  [7:0] rom2_a,
    input  logic  [7:0] rom2_d,
    output logic [13:0] rom3_a,
    input  logic  [7:0] rom3_d,

    output logic        ddr_byte_en,
    output logic [24:0] ddr_byte_addr,
    input  logic  [7:0] ddr_byte_q,
    input  logic        ddr_byte_rdy,

    input  logic        crt_flip,
    input  logic  [3:0] h_adj,
    input  logic  [3:0] v_adj,

    output logic  [7:0] video_r,
    output logic  [7:0] video_g,
    output logic  [7:0] video_b,
    output logic        video_hs,
    output logic        video_vs,
    output logic        video_hblank,
    output logic        video_vblank,

    output logic signed [15:0] audio,
    output logic        coin_lock,

    input  logic [15:0] hs_address,
    input  logic  [7:0] hs_data_in,
    output logic  [7:0] hs_data_out,
    input  logic        hs_write,

    output ram_pool_pkg::pram_i_t [8:0] pr_i,
    input  ram_pool_pkg::pram_o_t [8:0] pr_o
);

assign ce_pix        = 1'b0;
assign z80pa_0_i     = '0;
assign z80pa_1_i     = '0;
assign z80pa_2_i     = '0;
assign ay_0_i        = '0;
assign ay_1_i        = '0;
assign ay_2_i        = '0;
assign ay_3_i        = '0;

always_comb begin
    sn_0_i      = '0;
    sn_0_i.rst  = 1'b1;
    sn_0_i.wr_n = 1'b1;
    sn_0_i.cs_n = 1'b1;
    sn_1_i      = sn_0_i;
end
assign rom0_a        = '0;
assign rom1_a        = '0;
assign rom2_a        = '0;
assign rom3_a        = '0;
assign ddr_byte_en   = 1'b0;
assign ddr_byte_addr = '0;
assign video_r       = 8'd0;
assign video_g       = 8'd0;
assign video_b       = 8'd0;
assign video_hs      = 1'b0;
assign video_vs      = 1'b0;
assign video_hblank  = 1'b1;
assign video_vblank  = 1'b1;
assign audio         = 16'sd0;
assign coin_lock     = 1'b0;
assign hs_data_out   = 8'd0;
assign pr_i          = '0;

always_comb begin
    mc68705p3_0_i       = '0;
    mc68705p3_0_i.reset = 1'b1;
end

endmodule
