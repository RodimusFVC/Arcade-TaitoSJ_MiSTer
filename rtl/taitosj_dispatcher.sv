//============================================================================
//  taitosj_dispatcher - TaitoSJ shared pools and board select
//  Copyright (C) 2026 Rodimus
//============================================================================

module taitosj_dispatcher
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    input  logic  [7:0] variant,
    input  logic  [7:0] core_byte,
    input  logic  [7:0] game_flags2,
    input  logic [127:0] game_cfg,
    output logic        ce_pix,

    input  logic [63:0] in_ports,
    input  logic  [5:0] ext_btn,            // {P2 Btn 4-2, P1 Btn 4-2}

    input  logic [24:0] ioctl_addr,
    input  logic  [7:0] ioctl_dout,
    input  logic        ioctl_wr0,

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

    output logic signed [15:0] audio_l,
    output logic signed [15:0] audio_r,
    output logic        coin_lock,              // coin inputs blocked (coin lockout)

    input  logic [15:0] hs_address,
    input  logic  [7:0] hs_data_in,
    output logic  [7:0] hs_data_out,
    input  logic        hs_write
);

wire is_tsj = variant == 8'd1;

/////////////////////////////  Shared CPU / sound chip pool  /////////////////////////////

chip_pool_pkg::z80pa_i_t     z80pa_0_i, z80pa_1_i, tsj_z80pa_0_i, tsj_z80pa_1_i;
chip_pool_pkg::z80pa_o_t     z80pa_0_o, z80pa_1_o;
chip_pool_pkg::mc68705p3_i_t mc68705p3_0_i, tsj_mc68705p3_0_i, mcu_idle;
chip_pool_pkg::mc68705p3_o_t mc68705p3_0_o;
chip_pool_pkg::ay8910_i_t    ay_0_i, ay_1_i, ay_2_i, ay_3_i, tsj_ay_0_i, tsj_ay_1_i, tsj_ay_2_i, tsj_ay_3_i;
chip_pool_pkg::ay8910_o_t    ay_0_o, ay_1_o, ay_2_o, ay_3_o;
chip_pool_pkg::ay8910_i_t    ay_idle;

//   z80pa_0      main Z80: taitosj
t80sv_z80pa z80pa_0 (.clk(clk), .i(z80pa_0_i), .o(z80pa_0_o));

//   z80pa_1      sound Z80: taitosj
t80sv_z80pa z80pa_1 (.clk(clk), .i(z80pa_1_i), .o(z80pa_1_o));

//   mc68705p3_0  security MCU: taitosj (mcu, kikstart)
logic [7:0] mcu_pa_out, mcu_pa_latch, mcu_pb_out, mcu_pb_ddr;
logic       mcu_pa_wr_stb;
logic [3:0] mcu_pc_out, mcu_pc_ddr;

mc68705p3 mc68705p3_0
(
    .clk(clk), .ce_4m(mc68705p3_0_i.ce_4m), .reset(mc68705p3_0_i.reset), .irq_n(mc68705p3_0_i.irq_n),
    .pa_in(mc68705p3_0_i.pa_in), .pa_out(mcu_pa_out), .pa_latch_out(mcu_pa_latch), .pa_wr_stb(mcu_pa_wr_stb),
    .pb_in(mc68705p3_0_i.pb_in), .pb_out(mcu_pb_out), .pb_ddr(mcu_pb_ddr),
    .pc_in(mc68705p3_0_i.pc_in), .pc_out(mcu_pc_out), .pc_ddr(mcu_pc_ddr),
    .rom_wr(mc68705p3_0_i.rom_wr), .rom_addr(mc68705p3_0_i.rom_addr), .rom_data(mc68705p3_0_i.rom_data)
);

assign mc68705p3_0_o.pa_out       = mcu_pa_out;
assign mc68705p3_0_o.pa_latch_out = mcu_pa_latch;
assign mc68705p3_0_o.pa_wr_stb    = mcu_pa_wr_stb;
assign mc68705p3_0_o.pb_out       = mcu_pb_out;
assign mc68705p3_0_o.pb_ddr       = mcu_pb_ddr;
assign mc68705p3_0_o.pc_out       = mcu_pc_out;
assign mc68705p3_0_o.pc_ddr       = mcu_pc_ddr;

//   ay_0         AY-3-8910 IC53 (own mixing resistors: default flags, legacy output, 1K loads; port A / B read = DSW2 / DSW3): taitosj
//   ay_1         AY-3-8910 IC51 (outputs tied: single output, 1K; port A write = DAC, port B write = DAC volume): taitosj
//   ay_2         AY-3-8910 IC49 (outputs tied; port A write bits 7-4 = IN4 bits 7-4): taitosj
//   ay_3         AY-3-8910 IC50 (outputs tied; port B write bit 0 = sound NMI enable): taitosj
//   (built-in output tables = verify/gen_tables.py params 0 1 1000 1000 1000 and, tied, params 0 2 1000 1000 1000)
ay8910sv_fleet #(.PORTA_PINS(1'b1), .PORTB_PINS(1'b1)) ay_0 (.clk(clk), .i(ay_0_i), .o(ay_0_o));
ay8910sv_fleet #(.MIX3D(1'b1)) ay_1 (.clk(clk), .i(ay_1_i), .o(ay_1_o));
ay8910sv_fleet #(.MIX3D(1'b1)) ay_2 (.clk(clk), .i(ay_2_i), .o(ay_2_o));
ay8910sv_fleet #(.MIX3D(1'b1)) ay_3 (.clk(clk), .i(ay_3_i), .o(ay_3_o));

/////////////////////////////  Shared ROM blocks  /////////////////////////////

//   rom0 / rom1  packed store 0x00000-0x14FFF (84 KB = the largest set): per-set windows from game_cfg
//                port B = rom0 (main Z80: program, banked ROM, graphics ROM port), port A = load, then rom1 (sound Z80)
//                blocks: 0x00000-0x0FFFF 64K, 0x10000-0x13FFF 16K, 0x14000-0x14FFF 4K
//   mcu          0x15000-0x157FF: mc68705p3_0 internal EPROM (rom_wr)
//   rom2         0x16000-0x160FF: layer priority PROM (video)
localparam int          ROM_AW  = 17;
localparam logic [24:0] ROM_END = 25'h15000;
localparam logic [24:0] MCU_AT  = 25'h15000;
localparam logic [24:0] PROM_AT = 25'h16000;

logic [ROM_AW-1:0] rom0_a, rom1_a, tsj_rom0_a, tsj_rom1_a;
logic  [7:0]       rom0_d, rom1_d;
logic  [7:0]       rom2_a, tsj_rom2_a, rom2_d;

wire               rom_ld  = ioctl_wr0 && ioctl_addr < ROM_END;
wire [ROM_AW-1:0]  rom_pa  = ioctl_wr0 ? ioctl_addr[ROM_AW-1:0] : rom1_a;

function automatic [1:0] rom_blk(input logic [ROM_AW-1:0] a);
    rom_blk = !a[16] ? 2'd0 : (a[15:14] == 2'b00) ? 2'd1 : 2'd2;
endfunction

wire [1:0] blk_pa = rom_blk(rom_pa);
wire [1:0] blk_pb = rom_blk(rom0_a);
logic [1:0] blk_pa_q, blk_pb_q;
logic [7:0] rb0_qa, rb0_qb, rb1_qa, rb1_qb, rb2_qa, rb2_qb;

always_ff @(posedge clk) begin
    blk_pa_q <= blk_pa;
    blk_pb_q <= blk_pb;
end

dpram_dc #(.widthad_a(16)) rom_b0
(
    .clock_a(clk), .address_a(rom_pa[15:0]), .data_a(ioctl_dout), .wren_a(rom_ld && blk_pa == 2'd0), .q_a(rb0_qa),
    .clock_b(clk), .address_b(rom0_a[15:0]), .data_b(8'd0), .wren_b(1'b0), .q_b(rb0_qb)
);

dpram_dc #(.widthad_a(14)) rom_b1
(
    .clock_a(clk), .address_a(rom_pa[13:0]), .data_a(ioctl_dout), .wren_a(rom_ld && blk_pa == 2'd1), .q_a(rb1_qa),
    .clock_b(clk), .address_b(rom0_a[13:0]), .data_b(8'd0), .wren_b(1'b0), .q_b(rb1_qb)
);

dpram_dc #(.widthad_a(12)) rom_b2
(
    .clock_a(clk), .address_a(rom_pa[11:0]), .data_a(ioctl_dout), .wren_a(rom_ld && blk_pa == 2'd2), .q_a(rb2_qa),
    .clock_b(clk), .address_b(rom0_a[11:0]), .data_b(8'd0), .wren_b(1'b0), .q_b(rb2_qb)
);

assign rom1_d = (blk_pa_q == 2'd0) ? rb0_qa : (blk_pa_q == 2'd1) ? rb1_qa : rb2_qa;
assign rom0_d = (blk_pb_q == 2'd0) ? rb0_qb : (blk_pb_q == 2'd1) ? rb1_qb : rb2_qb;

dpram_dc #(.widthad_a(8)) rom_prom
(
    .clock_a(clk), .address_a(ioctl_addr[7:0]), .data_a(ioctl_dout),
    .wren_a(ioctl_wr0 && ioctl_addr[24:8] == PROM_AT[24:8]), .q_a(),
    .clock_b(clk), .address_b(rom2_a), .data_b(8'd0), .wren_b(1'b0), .q_b(rom2_d)
);

/////////////////////////////  Shared RAM pool  /////////////////////////////

//   block 0 (2K)    taitosj: main work RAM 8000-87FF (port A: main Z80 / MCU bus access; port B: hiscore)
//   block 1 (16K)   taitosj: character RAM 9000-BFFF + tilemap RAM C000-CFFF, offset = address - 9000 (port A: main Z80,
//                   hiscore while it holds the CPU; port B: video, tile codes and patterns time-multiplexed)
//   block 2 (256)   taitosj: column scroll + RAM D000-D0FF; kikstart: column scroll 8A00-8A5F (port A: main Z80; port B: video)
//   block 3 (256)   taitosj: sprite RAM D100-D1FF (port A: main Z80; port B: video)
//   block 4 (128)   taitosj: palette RAM D200-D27F (port A: main Z80; port B: video)
//   block 5 (2K)    taitosj kikstart: line scroll RAM D800-DFFF (port A: main Z80; port B: video)
//   block 6 (1K)    taitosj: sound work RAM 4000-43FF (port A: sound Z80)
//   block 7 (512)   taitosj: pixel line buffer, two lines (video, both ports)
//   block 8 (256)   taitosj: sprite line buffer (video, both ports)
localparam int RAM_BLOCKS = 9;

ram_pool_pkg::pram_i_t [RAM_BLOCKS-1:0] tsj_pr_i, pool_i;
ram_pool_pkg::pram_o_t [RAM_BLOCKS-1:0] pool_o;

assign pool_i = is_tsj ? tsj_pr_i : '0;

function automatic int ram_aw(input int n);
    case (n)
        0:       ram_aw = 11;
        1:       ram_aw = 14;
        2:       ram_aw = 8;
        3:       ram_aw = 8;
        4:       ram_aw = 7;
        5:       ram_aw = 11;
        6:       ram_aw = 10;
        7:       ram_aw = 9;
        8:       ram_aw = 8;
        default: ram_aw = 8;
    endcase
endfunction

genvar pn;
generate
    for (pn = 0; pn < RAM_BLOCKS; pn = pn + 1) begin : rpool
        localparam int AW = ram_aw(pn);
        dpram_dc #(.widthad_a(AW)) ram
        (
            .clock_a(clk), .address_a(pool_i[pn].a_addr[AW-1:0]), .data_a(pool_i[pn].a_d), .wren_a(pool_i[pn].a_we),
            .q_a(pool_o[pn].a_q),
            .clock_b(clk), .address_b(pool_i[pn].b_addr[AW-1:0]), .data_b(pool_i[pn].b_d), .wren_b(pool_i[pn].b_we),
            .q_b(pool_o[pn].b_q)
        );
    end
endgenerate

/////////////////////////////  Boards  /////////////////////////////

logic        tsj_ce, tsj_hs, tsj_vs, tsj_hb, tsj_vb;
logic  [7:0] tsj_r, tsj_g, tsj_b, tsj_hs_d;
logic signed [15:0] tsj_audio;
logic        tsj_coin_lock;

always_comb begin
    mcu_idle       = '0;
    mcu_idle.reset = 1'b1;
end

taitosj_board taitosj
(
    .clk(clk),
    .reset(reset | ~is_tsj),
    .pause(pause),
    .ce_pix(tsj_ce),
    .core_byte(core_byte),
    .game_flags2(game_flags2),
    .game_cfg(game_cfg),
    .in_ports(in_ports),
    .gear_btn(ext_btn),
    .z80pa_0_i(tsj_z80pa_0_i),
    .z80pa_0_o(z80pa_0_o),
    .z80pa_1_i(tsj_z80pa_1_i),
    .z80pa_1_o(z80pa_1_o),
    .mc68705p3_0_i(tsj_mc68705p3_0_i),
    .mc68705p3_0_o(mc68705p3_0_o),
    .ay_0_i(tsj_ay_0_i),
    .ay_0_o(ay_0_o),
    .ay_1_i(tsj_ay_1_i),
    .ay_1_o(ay_1_o),
    .ay_2_i(tsj_ay_2_i),
    .ay_2_o(ay_2_o),
    .ay_3_i(tsj_ay_3_i),
    .ay_3_o(ay_3_o),
    .rom0_a(tsj_rom0_a),
    .rom0_d(rom0_d),
    .rom1_a(tsj_rom1_a),
    .rom1_d(rom1_d),
    .rom2_a(tsj_rom2_a),
    .rom2_d(rom2_d),
    .crt_flip(crt_flip),
    .h_adj(h_adj),
    .v_adj(v_adj),
    .video_r(tsj_r),
    .video_g(tsj_g),
    .video_b(tsj_b),
    .video_hs(tsj_hs),
    .video_vs(tsj_vs),
    .video_hblank(tsj_hb),
    .video_vblank(tsj_vb),
    .audio(tsj_audio),
    .coin_lock(tsj_coin_lock),
    .hs_address(hs_address),
    .hs_data_in(hs_data_in),
    .hs_data_out(tsj_hs_d),
    .hs_write(hs_write),
    .pr_i(tsj_pr_i),
    .pr_o(pool_o)
);

assign z80pa_0_i = is_tsj ? tsj_z80pa_0_i : '0;
assign z80pa_1_i = is_tsj ? tsj_z80pa_1_i : '0;
always_comb begin
    ay_idle     = '0;
    ay_idle.rst = 1'b1;
end

assign ay_0_i    = is_tsj ? tsj_ay_0_i : ay_idle;
assign ay_1_i    = is_tsj ? tsj_ay_1_i : ay_idle;
assign ay_2_i    = is_tsj ? tsj_ay_2_i : ay_idle;
assign ay_3_i    = is_tsj ? tsj_ay_3_i : ay_idle;

always_comb begin
    mc68705p3_0_i          = is_tsj ? tsj_mc68705p3_0_i : mcu_idle;
    mc68705p3_0_i.rom_wr   = ioctl_wr0 && ioctl_addr[24:11] == MCU_AT[24:11];
    mc68705p3_0_i.rom_addr = ioctl_addr[10:0];
    mc68705p3_0_i.rom_data = ioctl_dout;
end

assign rom0_a = is_tsj ? tsj_rom0_a : '0;
assign rom1_a = is_tsj ? tsj_rom1_a : '0;
assign rom2_a = is_tsj ? tsj_rom2_a : 8'd0;

assign ce_pix       = is_tsj ? tsj_ce    : 1'b0;
assign video_r      = is_tsj ? tsj_r     : 8'd0;
assign video_g      = is_tsj ? tsj_g     : 8'd0;
assign video_b      = is_tsj ? tsj_b     : 8'd0;
assign video_hs     = is_tsj ? tsj_hs    : 1'b0;
assign video_vs     = is_tsj ? tsj_vs    : 1'b0;
assign video_hblank = is_tsj ? tsj_hb    : 1'b1;
assign video_vblank = is_tsj ? tsj_vb    : 1'b1;
assign audio_l      = is_tsj ? tsj_audio : 16'sd0;
assign audio_r      = is_tsj ? tsj_audio : 16'sd0;
assign hs_data_out  = is_tsj ? tsj_hs_d  : 8'd0;
assign coin_lock    = is_tsj & tsj_coin_lock;

endmodule
