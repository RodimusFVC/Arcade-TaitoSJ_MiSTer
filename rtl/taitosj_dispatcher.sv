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
    input  logic  [7:0] steer_pos,          // ctl_dial_mame counter (changela, ssrj wheel)
    input  logic        steer_rev,          // OSD steering direction reversed (ssrj: the board applies its PORT_REVERSE)
    input  logic  [7:0] pedal,              // ctl_pedal level (changela gas 0-2, ssrj pedal 0-7)

    input  logic [24:0] ioctl_addr,
    input  logic  [7:0] ioctl_dout,
    input  logic        ioctl_wr0,

    output logic        ddr_byte_en,        // DDR3 copy of index 0 (ddr_rom byte port): ROM_OFFCHIP regions
    output logic [24:0] ddr_byte_addr,
    input  logic  [7:0] ddr_byte_q,
    input  logic        ddr_byte_rdy,
    output logic        ddr_ram_we,         // DDR3 RAM write / row read (ddr_rom RAM_WR): flip frame buffer
    output logic [24:0] ddr_ram_addr,
    output logic [63:0] ddr_ram_din,
    output logic  [7:0] ddr_ram_be,
    input  logic        ddr_ram_wbusy,
    output logic        ddr_row_req,
    output logic [24:0] ddr_row_addr,
    input  logic [63:0] ddr_row_q,
    input  logic        ddr_row_rdy,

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
wire is_ru  = variant == 8'd2;
wire is_cp  = variant == 8'd3;
wire is_cl  = variant == 8'd4;
wire is_rv  = variant == 8'd5;
wire is_ss  = variant == 8'd6;
wire is_pn  = variant == 8'd7;

/////////////////////////////  Shared CPU / sound chip pool  /////////////////////////////

chip_pool_pkg::z80pa_i_t     z80pa_0_i, z80pa_1_i, tsj_z80pa_0_i, tsj_z80pa_1_i;
chip_pool_pkg::z80pa_o_t     z80pa_0_o, z80pa_1_o;
chip_pool_pkg::mc68705p3_i_t mc68705p3_0_i, tsj_mc68705p3_0_i, mcu_idle;
chip_pool_pkg::mc68705p3_o_t mc68705p3_0_o;
chip_pool_pkg::ay8910_i_t    ay_0_i, ay_1_i, ay_2_i, ay_3_i, tsj_ay_0_i, tsj_ay_1_i, tsj_ay_2_i, tsj_ay_3_i;
chip_pool_pkg::ay8910_o_t    ay_0_o, ay_1_o, ay_2_o, ay_3_o;
chip_pool_pkg::ay8910_i_t    ay_idle;
chip_pool_pkg::z80pa_i_t     z80pa_2_i;
chip_pool_pkg::z80pa_o_t     z80pa_2_o;
chip_pool_pkg::sn76489_i_t   sn_0_i, sn_1_i, sn_idle;
chip_pool_pkg::sn76489_o_t   sn_0_o, sn_1_o;

//   z80pa_0      main Z80: taitosj, roundup, chaknpop, changela, retofinv, ssrj, pitnrun
t80sv_z80pa z80pa_0 (.clk(clk), .i(z80pa_0_i), .o(z80pa_0_o));

//   z80pa_1      sound Z80: taitosj, roundup, retofinv, pitnrun
t80sv_z80pa z80pa_1 (.clk(clk), .i(z80pa_1_i), .o(z80pa_1_o));

//   z80pa_2      third Z80: retofinv sub CPU
t80sv_z80pa z80pa_2 (.clk(clk), .i(z80pa_2_i), .o(z80pa_2_o));

//   sn_0 / sn_1  SN76489A (VARIANT 1): retofinv (sound CPU 8000 / A000)
logic signed [10:0] sn_0_snd, sn_1_snd;
logic               sn_0_rdy, sn_1_rdy;

sn76489sv #(.VARIANT(1)) sn_0
(
    .rst(sn_0_i.rst), .clk(clk), .ce(sn_0_i.ce), .wr_n(sn_0_i.wr_n), .cs_n(sn_0_i.cs_n), .din(sn_0_i.din),
    .sound(sn_0_snd), .ready(sn_0_rdy)
);

sn76489sv #(.VARIANT(1)) sn_1
(
    .rst(sn_1_i.rst), .clk(clk), .ce(sn_1_i.ce), .wr_n(sn_1_i.wr_n), .cs_n(sn_1_i.cs_n), .din(sn_1_i.din),
    .sound(sn_1_snd), .ready(sn_1_rdy)
);

assign sn_0_o.sound = sn_0_snd;
assign sn_0_o.ready = sn_0_rdy;
assign sn_1_o.sound = sn_1_snd;
assign sn_1_o.ready = sn_1_rdy;

//   mc68705p3_0  security MCU: taitosj (mcu, kikstart), changela, retofinv (mcu sets: Taito 68705 interface), chaknpop
//                (Taito 68705 interface), pitnrun (mcu sets: main memory access)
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

//   ay_0         AY-3-8910 IC53 (own mixing resistors: default flags, legacy output, 1K loads; port A / B read = DSW2 / DSW3): taitosj;
//                AY #1 (ch_val, port A read = sound command): roundup; AY 1 (ch_val, port A / B read = DSWA / DSWB): changela,
//                chaknpop; AY (ch_val, port B read = IN3): ssrj; AY 1 (ch_val, port A / B read = sound command): pitnrun
//   ay_1         AY-3-8910 IC51 (outputs tied: single output, 1K; port A write = DAC, port B write = DAC volume): taitosj;
//                AY #2 (ch_val = default-flag channels): roundup; AY 2 (ch_val; port reads answered by the board): changela;
//                AY 2 (ch_val; port writes not connected): chaknpop; AY 2 (ch_val): pitnrun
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
//   rom2         0x16000-0x167FF: layer priority PROM (taitosj video) / colour PROM (roundup video) / state machine
//                PROM (changela video) / palette PROMs (retofinv video) / palette PROMs 1 and 2 (chaknpop video) /
//                palette PROMs (pitnrun video)
//   rom3         0x18000-0x1AFFF: graphics ROM (roundup video), 12 KB = the largest set; blocks 8K + 4K
//   vs0 / vs1    0x20000-0x30FFF: video ROM store, 68 KB = the largest set (changela), blocks 64K + 4K; port A = load,
//                then vs0, port B = vs1 (changela video; retofinv video: sprites / bg / fg tiles, colour lookup PROMs;
//                chaknpop video: sprite / char planes 0 and 1; ssrj video: tile planes 0 and 2 / 1; pitnrun video:
//                sprites, background, text tiles, spotlight masks)
//   ddr_byte_*   0x40000-0x7FFFF: Romar Triv question ROMs, DDR3 (ROM_OFFCHIP; the top level's ddr_rom)
localparam int          ROM_AW  = 17;
localparam logic [24:0] ROM_END = 25'h15000;
localparam logic [24:0] MCU_AT  = 25'h15000;
localparam logic [24:0] PROM_AT = 25'h16000;
localparam logic [24:0] GFX_AT  = 25'h18000;
localparam logic [24:0] VS_AT   = 25'h20000;
localparam logic [24:0] VS_END  = 25'h31000;

logic [ROM_AW-1:0] rom0_a, rom1_a, tsj_rom0_a, tsj_rom1_a;
logic  [7:0]       rom0_d, rom1_d;
logic [10:0]       rom2_a, cp_rom2_a;
logic  [9:0]       rv_rom2_a;
logic  [7:0]       tsj_rom2_a, ru_rom2_a, rom2_d;
logic [13:0]       rom3_a, ru_rom3_a;
logic  [7:0]       rom3_d, rg0_q, rg1_q;
logic [ROM_AW-1:0] ru_rom0_a, ru_rom1_a;
logic  [1:0]       rom3_sel;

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

dpram_dc #(.widthad_a(11)) rom_prom
(
    .clock_a(clk), .address_a(ioctl_addr[10:0]), .data_a(ioctl_dout),
    .wren_a(ioctl_wr0 && ioctl_addr[24:11] == PROM_AT[24:11]), .q_a(),
    .clock_b(clk), .address_b(rom2_a), .data_b(8'd0), .wren_b(1'b0), .q_b(rom2_d)
);

dpram_dc #(.widthad_a(13)) rom_g0
(
    .clock_a(clk), .address_a(ioctl_addr[12:0]), .data_a(ioctl_dout),
    .wren_a(ioctl_wr0 && ioctl_addr[24:13] == GFX_AT[24:13]), .q_a(),
    .clock_b(clk), .address_b(rom3_a[12:0]), .data_b(8'd0), .wren_b(1'b0), .q_b(rg0_q)
);

dpram_dc #(.widthad_a(12)) rom_g1
(
    .clock_a(clk), .address_a(ioctl_addr[11:0]), .data_a(ioctl_dout),
    .wren_a(ioctl_wr0 && ioctl_addr[24:12] == GFX_AT[24:12] + 13'd2), .q_a(),
    .clock_b(clk), .address_b(rom3_a[11:0]), .data_b(8'd0), .wren_b(1'b0), .q_b(rg1_q)
);

always_ff @(posedge clk) rom3_sel <= rom3_a[13:12];
assign rom3_d = !rom3_sel[1] ? rg0_q : rom3_sel[0] ? 8'h00 : rg1_q;

logic [16:0] vs0_a, vs1_a, cl_vs0_a, cl_vs1_a, cp_vs0_a, cp_vs1_a, ss_vs0_a, ss_vs1_a, pn_vs0_a, pn_vs1_a;
logic  [7:0] vs0_d, vs1_d, vb0_qa, vb0_qb, vb1_qa, vb1_qb;
logic        vs0_hi, vs1_hi;
wire         vs_ld  = ioctl_wr0 && ioctl_addr >= VS_AT && ioctl_addr < VS_END;
wire  [16:0] vs_ldo = ioctl_addr[16:0] - VS_AT[16:0];
wire  [16:0] vs_pa  = ioctl_wr0 ? vs_ldo : vs0_a;

dpram_dc #(.widthad_a(16)) rom_v0
(
    .clock_a(clk), .address_a(vs_pa[15:0]), .data_a(ioctl_dout), .wren_a(vs_ld && !vs_ldo[16]), .q_a(vb0_qa),
    .clock_b(clk), .address_b(vs1_a[15:0]), .data_b(8'd0), .wren_b(1'b0), .q_b(vb0_qb)
);

dpram_dc #(.widthad_a(12)) rom_v1
(
    .clock_a(clk), .address_a(vs_pa[11:0]), .data_a(ioctl_dout), .wren_a(vs_ld && vs_ldo[16]), .q_a(vb1_qa),
    .clock_b(clk), .address_b(vs1_a[11:0]), .data_b(8'd0), .wren_b(1'b0), .q_b(vb1_qb)
);

always_ff @(posedge clk) begin
    vs0_hi <= vs_pa[16];
    vs1_hi <= vs1_a[16];
end
assign vs0_d = vs0_hi ? vb1_qa : vb0_qa;
assign vs1_d = vs1_hi ? vb1_qb : vb0_qb;

/////////////////////////////  Shared RAM pool  /////////////////////////////

//   block 0 (2K)    taitosj: main work RAM 8000-87FF (port A: main Z80 / MCU bus access; port B: hiscore)
//                   retofinv: sound RAM 2000-27FF (port A: sound Z80)
//                   roundup: work RAM 8000-87FF, theportr 4000-47FF (port A: main Z80; port B: hiscore)
//                   changela: work RAM F000-F7FF (port A: main Z80)
//                   chaknpop: work RAM 8000-87FF (port A: main Z80; port B: hiscore)
//                   ssrj: work RAM E000-E7FF (port A: main Z80)
//                   pitnrun: work RAM 8000-87FF (port A: main Z80 / 68705 bus access; port B: hiscore)
//   block 1 (32K)   taitosj: character RAM 9000-BFFF + tilemap RAM C000-CFFF, offset = address - 9000 (port A: main Z80,
//                   hiscore while it holds the CPU; port B: video, tile codes and patterns time-multiplexed)
//                   roundup: video RAM 000-3FF, colour RAM 400-7FF (port A: main Z80, hiscore while paused; port B: video)
//                   minivadr: video RAM A000-BFFF, offset = address - A000 (port A: main Z80; port B: video)
//                   chaknpop: bitmap RAM, 4 planes of 8K, C000-FFFF = bank (planes 0-1 / 2-3) (port A: main Z80; port B: video)
//                   ssrj: video RAM C000-DFFF (port A: main Z80; port B: video)
//                   pitnrun: background tiles 9000-9FFF (port A: main Z80 / 68705 bus access; port B: video)
//                   changela: river RAM 000-7FF, tree RAM 800-FFF, state RAM 1000-10BF (3 copies of 64) (port A: main Z80
//                   through C000-C7FF; port B: video)
//                   retofinv: 8000-A7FF, offset = address - 8000 (port A: main / sub Z80 in alternate clocks, hiscore while
//                   paused; port B: video)
//   block 2 (256)   taitosj: column scroll + RAM D000-D0FF; kikstart: column scroll 8A00-8A5F (port A: main Z80; port B: video)
//                   roundup: 9800-98FF = column scroll / attributes 00-3F, sprites 40-5F, RAM 60-FF (port A: main Z80; port B: video)
//                   changela: colour RAM bits 7-0, 64 entries (port A: main Z80 A000-A07F; port B: video)
//                   chaknpop: attributes 9800-983F + sprites 9840-98FF (port A: main Z80; port B: video)
//                   ssrj: scroll RAM 80-E7 copied at vblank start (video, both ports)
//                   pitnrun: sprites A000-A0FF (port A: main Z80 / 68705 bus access; port B: video)
//   block 3 (256)   taitosj: sprite RAM D100-D1FF (port A: main Z80; port B: video); changela: sprite line buffer (video)
//                   pitnrun: sprite line buffer (video, both ports)
//   block 4 (128)   taitosj: palette RAM D200-D27F (port A: main Z80; port B: video); changela: colour RAM bit 8
//   block 5 (2K)    taitosj kikstart: line scroll RAM D800-DFFF (port A: main Z80; port B: video)
//                   changela: text RAM 9000-97FF (port A: main Z80; port B: video)
//                   ssrj: scroll RAM E800-EFFF (port A: main Z80; port B: video)
//                   pitnrun: text tiles 8800-8FFF (port A: main Z80 / 68705 bus access, hiscore while paused; port B: video)
//   block 6 (1K)    taitosj: sound work RAM 4000-43FF (port A: sound Z80); roundup: sound RAM 3800-3BFF (port A: sound Z80)
//                   changela: sprite RAM 8000-83FF (port A: main Z80; port B: video)
//                   retofinv: pixel line buffer, two lines of 512 (video, both ports)
//                   chaknpop: text RAM 9000-93FF (port A: main Z80; port B: video)
//                   ssrj: pixel line buffer, two lines of 512 (video, both ports)
//                   pitnrun: sound RAM 3800-3BFF (port A: sound Z80)
//   block 7 (512)   taitosj, roundup: pixel line buffer, two lines (video, both ports); changela: pen line buffer;
//                   retofinv: sprite line buffer; chaknpop: pixel line buffer, two lines; ssrj: object line buffer; pitnrun: pixel line buffer, two lines
//   block 8 (256)   taitosj, roundup: sprite line buffer (video, both ports); changela: tree state RAM 2 (video);
//                   chaknpop: sprite line buffer; ssrj: tilemap 0 row buffer; pitnrun: background row buffer
localparam int RAM_BLOCKS = 9;

ram_pool_pkg::pram_i_t [RAM_BLOCKS-1:0] tsj_pr_i, pool_i;
ram_pool_pkg::pram_o_t [RAM_BLOCKS-1:0] pool_o;

ram_pool_pkg::pram_i_t [RAM_BLOCKS-1:0] ru_pr_i, cp_pr_i, cl_pr_i, rv_pr_i, ss_pr_i, pn_pr_i;

assign pool_i = is_tsj ? tsj_pr_i : is_ru ? ru_pr_i : is_cp ? cp_pr_i : is_cl ? cl_pr_i : is_rv ? rv_pr_i :
                is_ss ? ss_pr_i : is_pn ? pn_pr_i : '0;

function automatic int ram_aw(input int n);
    case (n)
        0:       ram_aw = 11;
        1:       ram_aw = 15;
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

logic        ru_ce, ru_hs, ru_vs, ru_hb, ru_vb;
logic  [7:0] ru_r, ru_g, ru_b, ru_hs_d;
logic signed [15:0] ru_audio;
logic        ru_ddr_en;
logic [24:0] ru_ddr_a;
chip_pool_pkg::z80pa_i_t  ru_z80pa_0_i, ru_z80pa_1_i;
chip_pool_pkg::ay8910_i_t ru_ay_0_i, ru_ay_1_i;

roundup_board roundup
(
    .clk(clk),
    .reset(reset | ~is_ru),
    .pause(pause),
    .ce_pix(ru_ce),
    .core_byte(core_byte),
    .game_flags2(game_flags2),
    .game_cfg(game_cfg),
    .in_ports(in_ports),
    .z80pa_0_i(ru_z80pa_0_i),
    .z80pa_0_o(z80pa_0_o),
    .z80pa_1_i(ru_z80pa_1_i),
    .z80pa_1_o(z80pa_1_o),
    .ay_0_i(ru_ay_0_i),
    .ay_0_o(ay_0_o),
    .ay_1_i(ru_ay_1_i),
    .ay_1_o(ay_1_o),
    .rom0_a(ru_rom0_a),
    .rom0_d(rom0_d),
    .rom1_a(ru_rom1_a),
    .rom1_d(rom1_d),
    .rom2_a(ru_rom2_a),
    .rom2_d(rom2_d),
    .rom3_a(ru_rom3_a),
    .rom3_d(rom3_d),
    .ddr_byte_en(ru_ddr_en),
    .ddr_byte_addr(ru_ddr_a),
    .ddr_byte_q(ddr_byte_q),
    .ddr_byte_rdy(ddr_byte_rdy),
    .crt_flip(crt_flip),
    .h_adj(h_adj),
    .v_adj(v_adj),
    .video_r(ru_r),
    .video_g(ru_g),
    .video_b(ru_b),
    .video_hs(ru_hs),
    .video_vs(ru_vs),
    .video_hblank(ru_hb),
    .video_vblank(ru_vb),
    .audio(ru_audio),
    .hs_address(hs_address),
    .hs_data_in(hs_data_in),
    .hs_data_out(ru_hs_d),
    .hs_write(hs_write),
    .pr_i(ru_pr_i),
    .pr_o(pool_o)
);

logic        cp_ce, cp_hs, cp_vs, cp_hb, cp_vb;
logic  [7:0] cp_r, cp_g, cp_b;
logic  [7:0] cp_hs_d;
logic signed [15:0] cp_audio;
logic [ROM_AW-1:0] cp_rom0_a;
chip_pool_pkg::z80pa_i_t     cp_z80pa_0_i;
chip_pool_pkg::mc68705p3_i_t cp_mc68705p3_0_i;
chip_pool_pkg::ay8910_i_t    cp_ay_0_i, cp_ay_1_i;

chaknpop_board chaknpop
(
    .clk(clk),
    .reset(reset | ~is_cp),
    .pause(pause),
    .ce_pix(cp_ce),
    .game_flags2(game_flags2),
    .game_cfg(game_cfg),
    .in_ports(in_ports),
    .z80pa_0_i(cp_z80pa_0_i),
    .z80pa_0_o(z80pa_0_o),
    .mc68705p3_0_i(cp_mc68705p3_0_i),
    .mc68705p3_0_o(mc68705p3_0_o),
    .ay_0_i(cp_ay_0_i),
    .ay_0_o(ay_0_o),
    .ay_1_i(cp_ay_1_i),
    .ay_1_o(ay_1_o),
    .rom0_a(cp_rom0_a),
    .rom0_d(rom0_d),
    .rom2_a(cp_rom2_a),
    .rom2_d(rom2_d),
    .vs0_a(cp_vs0_a),
    .vs0_d(vs0_d),
    .vs1_a(cp_vs1_a),
    .vs1_d(vs1_d),
    .crt_flip(crt_flip),
    .h_adj(h_adj),
    .v_adj(v_adj),
    .video_r(cp_r),
    .video_g(cp_g),
    .video_b(cp_b),
    .video_hs(cp_hs),
    .video_vs(cp_vs),
    .video_hblank(cp_hb),
    .video_vblank(cp_vb),
    .audio(cp_audio),
    .hs_address(hs_address),
    .hs_data_in(hs_data_in),
    .hs_data_out(cp_hs_d),
    .hs_write(hs_write),
    .pr_i(cp_pr_i),
    .pr_o(pool_o)
);

logic        cl_ce, cl_hs, cl_vs, cl_hb, cl_vb, cl_fb_hbl, cl_fb_vbl, cl_fb_ohbl, cl_fb_ovbl;
logic  [7:0] cl_fb_din, cl_fb_dout;
logic  [7:0] cl_r, cl_g, cl_b, cl_rom2_a;
logic signed [15:0] cl_audio;
logic [ROM_AW-1:0] cl_rom0_a;
chip_pool_pkg::z80pa_i_t     cl_z80pa_0_i;
chip_pool_pkg::mc68705p3_i_t cl_mc68705p3_0_i;
chip_pool_pkg::ay8910_i_t    cl_ay_0_i, cl_ay_1_i;

changela_board changela
(
    .clk(clk),
    .reset(reset | ~is_cl),
    .pause(pause),
    .ce_pix(cl_ce),
    .game_cfg(game_cfg),
    .in_ports(in_ports),
    .wheel_in(steer_pos),
    .gas_in(pedal[1:0]),
    .z80pa_0_i(cl_z80pa_0_i),
    .z80pa_0_o(z80pa_0_o),
    .mc68705p3_0_i(cl_mc68705p3_0_i),
    .mc68705p3_0_o(mc68705p3_0_o),
    .ay_0_i(cl_ay_0_i),
    .ay_0_o(ay_0_o),
    .ay_1_i(cl_ay_1_i),
    .ay_1_o(ay_1_o),
    .rom0_a(cl_rom0_a),
    .rom0_d(rom0_d),
    .rom2_a(cl_rom2_a),
    .rom2_d(rom2_d),
    .vs0_a(cl_vs0_a),
    .vs0_d(vs0_d),
    .vs1_a(cl_vs1_a),
    .vs1_d(vs1_d),
    .crt_flip(crt_flip),
    .h_adj(h_adj),
    .v_adj(v_adj),
    .video_r(cl_r),
    .video_g(cl_g),
    .video_b(cl_b),
    .video_hs(cl_hs),
    .video_vs(cl_vs),
    .video_hblank(cl_hb),
    .video_vblank(cl_vb),
    .fb_din(cl_fb_din),
    .fb_hbl(cl_fb_hbl),
    .fb_vbl(cl_fb_vbl),
    .fb_dout(cl_fb_dout),
    .fb_ohbl(cl_fb_ohbl),
    .fb_ovbl(cl_fb_ovbl),
    .audio(cl_audio),
    .pr_i(cl_pr_i),
    .pr_o(pool_o)
);

logic        rv_ce, rv_hs, rv_vs, rv_hb, rv_vb;
logic  [7:0] rv_r, rv_g, rv_b, rv_hs_d;
logic signed [15:0] rv_audio;
logic [ROM_AW-1:0] rv_rom0_a, rv_rom1_a;
logic [16:0] rv_vs0_a, rv_vs1_a;
chip_pool_pkg::z80pa_i_t     rv_z80pa_0_i, rv_z80pa_1_i, rv_z80pa_2_i;
chip_pool_pkg::mc68705p3_i_t rv_mc68705p3_0_i;
chip_pool_pkg::sn76489_i_t   rv_sn_0_i, rv_sn_1_i;

retofinv_board retofinv
(
    .clk(clk),
    .reset(reset | ~is_rv),
    .pause(pause),
    .ce_pix(rv_ce),
    .game_flags2(game_flags2),
    .game_cfg(game_cfg),
    .in_ports(in_ports),
    .z80pa_0_i(rv_z80pa_0_i),
    .z80pa_0_o(z80pa_0_o),
    .z80pa_1_i(rv_z80pa_1_i),
    .z80pa_1_o(z80pa_1_o),
    .z80pa_2_i(rv_z80pa_2_i),
    .z80pa_2_o(z80pa_2_o),
    .mc68705p3_0_i(rv_mc68705p3_0_i),
    .mc68705p3_0_o(mc68705p3_0_o),
    .sn_0_i(rv_sn_0_i),
    .sn_0_o(sn_0_o),
    .sn_1_i(rv_sn_1_i),
    .sn_1_o(sn_1_o),
    .rom0_a(rv_rom0_a),
    .rom0_d(rom0_d),
    .rom1_a(rv_rom1_a),
    .rom1_d(rom1_d),
    .rom2_a(rv_rom2_a),
    .rom2_d(rom2_d),
    .vs0_a(rv_vs0_a),
    .vs0_d(vs0_d),
    .vs1_a(rv_vs1_a),
    .vs1_d(vs1_d),
    .crt_flip(crt_flip),
    .h_adj(h_adj),
    .v_adj(v_adj),
    .video_r(rv_r),
    .video_g(rv_g),
    .video_b(rv_b),
    .video_hs(rv_hs),
    .video_vs(rv_vs),
    .video_hblank(rv_hb),
    .video_vblank(rv_vb),
    .audio(rv_audio),
    .hs_address(hs_address),
    .hs_data_in(hs_data_in),
    .hs_data_out(rv_hs_d),
    .hs_write(hs_write),
    .pr_i(rv_pr_i),
    .pr_o(pool_o)
);

logic        ss_ce, ss_hs, ss_vs, ss_hb, ss_vb;
logic  [7:0] ss_r, ss_g, ss_b;
logic signed [15:0] ss_audio;
logic [ROM_AW-1:0] ss_rom0_a;
chip_pool_pkg::z80pa_i_t  ss_z80pa_0_i;
chip_pool_pkg::ay8910_i_t ss_ay_0_i;

ssrj_board ssrj
(
    .clk(clk),
    .reset(reset | ~is_ss),
    .pause(pause),
    .ce_pix(ss_ce),
    .game_cfg(game_cfg),
    .in_ports(in_ports),
    .wheel_in(steer_pos),
    .wheel_rev(steer_rev),
    .gas_in(pedal[2:0]),
    .z80pa_0_i(ss_z80pa_0_i),
    .z80pa_0_o(z80pa_0_o),
    .ay_0_i(ss_ay_0_i),
    .ay_0_o(ay_0_o),
    .rom0_a(ss_rom0_a),
    .rom0_d(rom0_d),
    .vs0_a(ss_vs0_a),
    .vs0_d(vs0_d),
    .vs1_a(ss_vs1_a),
    .vs1_d(vs1_d),
    .crt_flip(crt_flip),
    .h_adj(h_adj),
    .v_adj(v_adj),
    .video_r(ss_r),
    .video_g(ss_g),
    .video_b(ss_b),
    .video_hs(ss_hs),
    .video_vs(ss_vs),
    .video_hblank(ss_hb),
    .video_vblank(ss_vb),
    .audio(ss_audio),
    .pr_i(ss_pr_i),
    .pr_o(pool_o)
);

logic        pn_ce, pn_hs, pn_vs, pn_hb, pn_vb;
logic  [7:0] pn_r, pn_g, pn_b, pn_hs_d;
logic  [6:0] pn_rom2_a;
logic signed [15:0] pn_audio;
logic [ROM_AW-1:0] pn_rom0_a, pn_rom1_a;
chip_pool_pkg::z80pa_i_t     pn_z80pa_0_i, pn_z80pa_1_i;
chip_pool_pkg::mc68705p3_i_t pn_mc68705p3_0_i;
chip_pool_pkg::ay8910_i_t    pn_ay_0_i, pn_ay_1_i;

pitnrun_board pitnrun
(
    .clk(clk),
    .reset(reset | ~is_pn),
    .pause(pause),
    .ce_pix(pn_ce),
    .game_flags2(game_flags2),
    .game_cfg(game_cfg),
    .in_ports(in_ports),
    .z80pa_0_i(pn_z80pa_0_i),
    .z80pa_0_o(z80pa_0_o),
    .z80pa_1_i(pn_z80pa_1_i),
    .z80pa_1_o(z80pa_1_o),
    .mc68705p3_0_i(pn_mc68705p3_0_i),
    .mc68705p3_0_o(mc68705p3_0_o),
    .ay_0_i(pn_ay_0_i),
    .ay_0_o(ay_0_o),
    .ay_1_i(pn_ay_1_i),
    .ay_1_o(ay_1_o),
    .rom0_a(pn_rom0_a),
    .rom0_d(rom0_d),
    .rom1_a(pn_rom1_a),
    .rom1_d(rom1_d),
    .rom2_a(pn_rom2_a),
    .rom2_d(rom2_d),
    .vs0_a(pn_vs0_a),
    .vs0_d(vs0_d),
    .vs1_a(pn_vs1_a),
    .vs1_d(vs1_d),
    .crt_flip(crt_flip),
    .h_adj(h_adj),
    .v_adj(v_adj),
    .video_r(pn_r),
    .video_g(pn_g),
    .video_b(pn_b),
    .video_hs(pn_hs),
    .video_vs(pn_vs),
    .video_hblank(pn_hb),
    .video_vblank(pn_vb),
    .audio(pn_audio),
    .hs_address(hs_address),
    .hs_data_in(hs_data_in),
    .hs_data_out(pn_hs_d),
    .hs_write(hs_write),
    .pr_i(pn_pr_i),
    .pr_o(pool_o)
);

/////////////////////////////  Flip frame buffer (DDR3)  /////////////////////////////

//   crt_flip_ddr   changela: pen before the colour RAM; en = ROT180 flag (game_flags2 [0]) ^ CRT flip; DDR3 index-0
//                  0x100000-0x11FFFF (two 248 x 224 buffers, 256-byte lines)
logic [15:0] fb_urun;
logic [11:0] fb_fetch_max;

crt_flip_ddr #(.W(248), .H(224), .BASE(25'h0100000)) cl_fb
(
    .clk(clk), .reset(reset | ~is_cl), .ce_pix(cl_ce), .en(game_flags2[0] ^ crt_flip),
    .din(cl_fb_din), .in_hbl(cl_fb_hbl), .in_vbl(cl_fb_vbl), .dout(cl_fb_dout), .out_hbl(cl_fb_ohbl), .out_vbl(cl_fb_ovbl),
    .ram_we(ddr_ram_we), .ram_addr(ddr_ram_addr), .ram_din(ddr_ram_din), .ram_be(ddr_ram_be), .ram_wbusy(ddr_ram_wbusy),
    .row_req(ddr_row_req), .row_addr(ddr_row_addr), .row_q(ddr_row_q), .row_rdy(ddr_row_rdy),
    .urun(fb_urun), .fetch_max(fb_fetch_max)
);

assign z80pa_0_i = is_tsj ? tsj_z80pa_0_i : is_ru ? ru_z80pa_0_i : is_cp ? cp_z80pa_0_i : is_cl ? cl_z80pa_0_i :
                   is_rv ? rv_z80pa_0_i : is_ss ? ss_z80pa_0_i : is_pn ? pn_z80pa_0_i : '0;
assign z80pa_1_i = is_tsj ? tsj_z80pa_1_i : is_ru ? ru_z80pa_1_i : is_rv ? rv_z80pa_1_i : is_pn ? pn_z80pa_1_i : '0;
always_comb begin
    ay_idle     = '0;
    ay_idle.rst = 1'b1;
end

assign ay_0_i    = is_tsj ? tsj_ay_0_i : is_ru ? ru_ay_0_i : is_cp ? cp_ay_0_i : is_cl ? cl_ay_0_i : is_ss ? ss_ay_0_i :
                   is_pn ? pn_ay_0_i : ay_idle;
assign ay_1_i    = is_tsj ? tsj_ay_1_i : is_ru ? ru_ay_1_i : is_cp ? cp_ay_1_i : is_cl ? cl_ay_1_i : is_pn ? pn_ay_1_i :
                   ay_idle;
assign ay_2_i    = is_tsj ? tsj_ay_2_i : ay_idle;
assign ay_3_i    = is_tsj ? tsj_ay_3_i : ay_idle;

always_comb begin
    sn_idle     = '0;
    sn_idle.rst = 1'b1;
    sn_idle.wr_n = 1'b1;
    sn_idle.cs_n = 1'b1;
end

assign z80pa_2_i = is_rv ? rv_z80pa_2_i : '0;
assign sn_0_i    = is_rv ? rv_sn_0_i : sn_idle;
assign sn_1_i    = is_rv ? rv_sn_1_i : sn_idle;

wire unused_pool = &{1'b0, pedal[7:3], fb_urun, fb_fetch_max};

always_comb begin
    mc68705p3_0_i          = is_tsj ? tsj_mc68705p3_0_i : is_cp ? cp_mc68705p3_0_i : is_cl ? cl_mc68705p3_0_i :
                             is_rv ? rv_mc68705p3_0_i : is_pn ? pn_mc68705p3_0_i : mcu_idle;
    mc68705p3_0_i.rom_wr   = ioctl_wr0 && ioctl_addr[24:11] == MCU_AT[24:11];
    mc68705p3_0_i.rom_addr = ioctl_addr[10:0];
    mc68705p3_0_i.rom_data = ioctl_dout;
end

assign rom0_a = is_tsj ? tsj_rom0_a : is_ru ? ru_rom0_a : is_cp ? cp_rom0_a : is_cl ? cl_rom0_a : is_rv ? rv_rom0_a :
                is_ss ? ss_rom0_a : is_pn ? pn_rom0_a : '0;
assign rom1_a = is_tsj ? tsj_rom1_a : is_ru ? ru_rom1_a : is_rv ? rv_rom1_a : is_pn ? pn_rom1_a : '0;
assign rom2_a = is_tsj ? {3'b000, tsj_rom2_a} : is_ru ? {3'b000, ru_rom2_a} : is_cp ? cp_rom2_a :
                is_cl ? {3'b000, cl_rom2_a} : is_rv ? {1'b0, rv_rom2_a} : is_pn ? {4'd0, pn_rom2_a} : 11'd0;
assign vs0_a  = is_cp ? cp_vs0_a : is_cl ? cl_vs0_a : is_rv ? rv_vs0_a : is_ss ? ss_vs0_a : is_pn ? pn_vs0_a : 17'd0;
assign vs1_a  = is_cp ? cp_vs1_a : is_cl ? cl_vs1_a : is_rv ? rv_vs1_a : is_ss ? ss_vs1_a : is_pn ? pn_vs1_a : 17'd0;
assign rom3_a = is_ru ? ru_rom3_a : 14'd0;

assign ddr_byte_en   = is_ru & ru_ddr_en;
assign ddr_byte_addr = ru_ddr_a;

assign ce_pix       = is_tsj ? tsj_ce    : is_ru ? ru_ce    : is_cp ? cp_ce    : is_cl ? cl_ce :
                      is_rv ? rv_ce : is_ss ? ss_ce : is_pn ? pn_ce : 1'b0;
assign video_r      = is_tsj ? tsj_r     : is_ru ? ru_r     : is_cp ? cp_r     : is_cl ? cl_r :
                      is_rv ? rv_r : is_ss ? ss_r : is_pn ? pn_r : 8'd0;
assign video_g      = is_tsj ? tsj_g     : is_ru ? ru_g     : is_cp ? cp_g     : is_cl ? cl_g :
                      is_rv ? rv_g : is_ss ? ss_g : is_pn ? pn_g : 8'd0;
assign video_b      = is_tsj ? tsj_b     : is_ru ? ru_b     : is_cp ? cp_b     : is_cl ? cl_b :
                      is_rv ? rv_b : is_ss ? ss_b : is_pn ? pn_b : 8'd0;
assign video_hs     = is_tsj ? tsj_hs    : is_ru ? ru_hs    : is_cp ? cp_hs    : is_cl ? cl_hs :
                      is_rv ? rv_hs : is_ss ? ss_hs : is_pn ? pn_hs : 1'b0;
assign video_vs     = is_tsj ? tsj_vs    : is_ru ? ru_vs    : is_cp ? cp_vs    : is_cl ? cl_vs :
                      is_rv ? rv_vs : is_ss ? ss_vs : is_pn ? pn_vs : 1'b0;
assign video_hblank = is_tsj ? tsj_hb    : is_ru ? ru_hb    : is_cp ? cp_hb    : is_cl ? cl_hb :
                      is_rv ? rv_hb : is_ss ? ss_hb : is_pn ? pn_hb : 1'b1;
assign video_vblank = is_tsj ? tsj_vb    : is_ru ? ru_vb    : is_cp ? cp_vb    : is_cl ? cl_vb :
                      is_rv ? rv_vb : is_ss ? ss_vb : is_pn ? pn_vb : 1'b1;
assign audio_l      = is_tsj ? tsj_audio : is_ru ? ru_audio : is_cp ? cp_audio : is_cl ? cl_audio : is_rv ? rv_audio :
                      is_ss ? ss_audio : is_pn ? pn_audio : 16'sd0;
assign audio_r      = is_tsj ? tsj_audio : is_ru ? ru_audio : is_cp ? cp_audio : is_cl ? cl_audio : is_rv ? rv_audio :
                      is_ss ? ss_audio : is_pn ? pn_audio : 16'sd0;
assign hs_data_out  = is_tsj ? tsj_hs_d  : is_ru ? ru_hs_d  : is_cp ? cp_hs_d : is_rv ? rv_hs_d : is_pn ? pn_hs_d : 8'd0;
assign coin_lock    = is_tsj & tsj_coin_lock;

endmodule
