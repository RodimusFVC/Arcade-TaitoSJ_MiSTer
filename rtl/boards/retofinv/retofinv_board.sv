//============================================================================
//  retofinv_board - Return of the Invaders (retofinv.cpp, every set): main, sub and sound Z80, Taito 68705 MCU
//  interface (mcu sets), two SN76489A, fg / bg tilemaps and 64 sprites (retofinv_video).
//  Copyright (C) 2026 Rodimus
//  Based on MAME retofinv.cpp (Jarek Parchanski, Andrea Mazzoleni, BSD-3-Clause)
//  Based on MAME taito68705.cpp (David Haywood, Vas Crabb, BSD-3-Clause)
//
//  Clocks from the 48 MHz core clock (exact average rates): pixel 6.144 MHz (18.432 MHz / 3, +16 / 125), main / sub /
//  sound Z80 3.072 MHz (every second pixel enable, p / n phases), 68705 oscillator 3.072 MHz, SN76489A 3.072 MHz.
//  Main Z80: 0000-7FFF ROM, 8000-87FF fg video RAM, 8800-9FFF shared RAM, A000-A7FF bg video RAM, B800-B802 flip / fg
//  bank / bg bank, C000-C007 inputs (C003 MCU status), C800-C807 LS259, D000 watchdog, D800 sound command, E000 / E800
//  MCU data, F800 sound CPU 6000 latch. Sub Z80: 0000-7FFF ROM, 8000-A7FF the same RAM, C800-C807 LS259. Sound Z80:
//  0000-1FFF / E000-FFFF ROM, 2000-27FF RAM, 4000 sound command (pending = IRQ), 6000 latch, 8000 / A000 SN76489A.
//  LS259: Q0 main IRQ enable, Q1 coin lockout, Q2 sound CPU run, Q3 MCU run, Q4 sub IRQ enable, Q5 sub CPU run.
//  Pools: z80pa_0 main, z80pa_2 sub, z80pa_1 sound, mc68705p3_0, sn_0 / sn_1. RAM pool: 0 sound RAM, 1 8000-A7FF
//  (A: main / sub in alternate clocks, hiscore while paused; B: video), 6 pixel line buffer, 7 sprite line buffer.
//  ROM: rom0 main window 0, rom1 sub window 1 / sound window 2 in alternate clocks, rom2 palette PROMs, video ROM
//  store ports 0 / 1. game_flags2: [0] 68705 fitted, [1] bootleg colour lookup PROM.
//  Inputs: in_ports slots P1, P2, SYSTEM, DSW1, DSW2, DSW3.
//============================================================================

module retofinv_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    output logic        ce_pix,

    input  logic  [7:0] game_flags2,
    input  logic [127:0] game_cfg,
    input  logic [63:0] in_ports,

    output chip_pool_pkg::z80pa_i_t     z80pa_0_i,
    input  chip_pool_pkg::z80pa_o_t     z80pa_0_o,
    output chip_pool_pkg::z80pa_i_t     z80pa_1_i,
    input  chip_pool_pkg::z80pa_o_t     z80pa_1_o,
    output chip_pool_pkg::z80pa_i_t     z80pa_2_i,
    input  chip_pool_pkg::z80pa_o_t     z80pa_2_o,
    output chip_pool_pkg::mc68705p3_i_t mc68705p3_0_i,
    input  chip_pool_pkg::mc68705p3_o_t mc68705p3_0_o,
    output chip_pool_pkg::sn76489_i_t   sn_0_i,
    input  chip_pool_pkg::sn76489_o_t   sn_0_o,
    output chip_pool_pkg::sn76489_i_t   sn_1_i,
    input  chip_pool_pkg::sn76489_o_t   sn_1_o,

    output logic [16:0] rom0_a,
    input  logic  [7:0] rom0_d,
    output logic [16:0] rom1_a,
    input  logic  [7:0] rom1_d,
    output logic  [9:0] rom2_a,
    input  logic  [7:0] rom2_d,
    output logic [16:0] vs0_a,
    input  logic  [7:0] vs0_d,
    output logic [16:0] vs1_a,
    input  logic  [7:0] vs1_d,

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

    input  logic [15:0] hs_address,
    input  logic  [7:0] hs_data_in,
    output logic  [7:0] hs_data_out,
    input  logic        hs_write,

    output ram_pool_pkg::pram_i_t [8:0] pr_i,
    input  ram_pool_pkg::pram_o_t [8:0] pr_o
);

wire has_mcu = game_flags2[0];
wire boot_cl = game_flags2[1];

/////////////////////////////  Clock enables, reset  /////////////////////////////

logic [6:0]  pacc;                  // pixel: +16 / 125 of 48 MHz
logic        pdiv;
logic [1:0]  pz;
logic [3:0]  wd_hold;
logic        wd_fire;
logic [13:0] vhold;
logic        pix_ce;

// RASTER-DERIVED-20261203 begin: the reference model gives 288 x 224 at 60.58 Hz with no blanking; the board's raster
// is 384 x 264 at 18.432 MHz / 3 (60.61 Hz), visible lines 16-239, vblank interrupt at line 240. The raster starts 24
// lines after the core reset (less 3 pixels, the T80's first fetch), so the first vblank comes one frame after it.
localparam logic [13:0] VSTART = 14'd9213;
// RASTER-DERIVED-20261203 end

wire run  = ~(pause | pz[0] | pz[1]);
wire brst = reset | (wd_hold != 4'd0);

always_ff @(posedge clk) begin
    pz <= {pz[0], pause};
    if (reset) begin
        pacc    <= 7'd0;
        pdiv    <= 1'b0;
        pix_ce  <= 1'b0;
        wd_hold <= 4'd0;
        vhold   <= VSTART;
    end else begin
        pix_ce <= pacc >= 7'd109;
        pacc   <= (pacc >= 7'd109) ? pacc - 7'd109 : pacc + 7'd16;
        if (pix_ce) begin
            pdiv <= ~pdiv;
            if (vhold != 14'd0) vhold <= vhold - 14'd1;
        end
        if (wd_fire) wd_hold <= 4'd15;
        else if (wd_hold != 4'd0) wd_hold <= wd_hold - 4'd1;
    end
end

wire cpu_p  = run && pix_ce && !pdiv;
wire cpu_n  = run && pix_ce &&  pdiv;
wire c3_ce  = run && pix_ce &&  pdiv;           // 3.072 MHz: 68705 oscillator, SN76489A clock

assign ce_pix = pix_ce;

/////////////////////////////  CPU buses  /////////////////////////////

chip_pool_pkg::z80pa_o_t mz, sz, az;           // main, sub, sound
assign mz = z80pa_0_o;
assign sz = z80pa_2_o;
assign az = z80pa_1_o;

wire        m_rdc = ~mz.mreq_n & ~mz.rd_n;
wire        m_wrc = ~mz.mreq_n & ~mz.wr_n;
wire        s_rdc = ~sz.mreq_n & ~sz.rd_n;
wire        s_wrc = ~sz.mreq_n & ~sz.wr_n;
wire        a_rdc = ~az.mreq_n & ~az.rd_n;
wire        a_wrc = ~az.mreq_n & ~az.wr_n;
logic       m_wrc_q, s_wrc_q, a_wrc_q, m_rdc_q, a_rdc_q;
wire        m_wstb = m_wrc && !m_wrc_q;
wire        s_wstb = s_wrc && !s_wrc_q;
wire        a_wstb = a_wrc && !a_wrc_q;
wire        m_rstb = m_rdc && !m_rdc_q;
wire        a_rstb = a_rdc && !a_rdc_q;
wire [15:0] ma = mz.a, sa = sz.a, aa = az.a;

// main / sub address decode
wire m_rom  = !ma[15];
wire m_ram  = ma[15:13] == 3'b100 || ma[15:11] == 5'b10100;        // 8000-A7FF
wire m_gfx  = ma[15:2] == 14'h2E00 && ma[1:0] != 2'd3;              // B800-B802
wire m_lat  = ma[15:3] == 13'h1900;                                 // C800-C807
wire s_rom  = !sa[15];
wire s_ram  = sa[15:13] == 3'b100 || sa[15:11] == 5'b10100;
wire s_lat  = sa[15:3] == 13'h1900;
wire a_rom  = aa[15:13] == 3'b000 || aa[15:13] == 3'b111;          // 0000-1FFF, E000-FFFF (unloaded: 00)
wire a_ram  = aa[15:11] == 5'b00100;                                // 2000-27FF

/////////////////////////////  Shared RAM / ROM ports: main and sub (sub and sound) in alternate clocks  /////////////////////////////

logic        sl, sl_q;
logic        m_wp, s_wp;                        // RAM write pending
logic  [7:0] m_ram_q, s_ram_q, s_rom_q, a_rom_q;

always_ff @(posedge clk) begin
    sl   <= ~sl;
    sl_q <= sl;
    m_wrc_q <= m_wrc;
    s_wrc_q <= s_wrc;
    a_wrc_q <= a_wrc;
    m_rdc_q <= m_rdc;
    a_rdc_q <= a_rdc;
    if (brst) begin
        m_wp <= 1'b0;
        s_wp <= 1'b0;
    end else begin
        if (m_wstb && m_ram) m_wp <= 1'b1;
        else if (!sl && !pause) m_wp <= 1'b0;
        if (s_wstb && s_ram) s_wp <= 1'b1;
        else if (sl && !pause) s_wp <= 1'b0;
    end
    if (!sl_q) m_ram_q <= pr_o[1].a_q;
    else       s_ram_q <= pr_o[1].a_q;
    if (!sl_q) s_rom_q <= rom1_d;
    else       a_rom_q <= rom1_d;
end

wire [15:0] m_off = ma - 16'h8000;
wire [15:0] s_off = sa - 16'h8000;

// ROM windows (game-ID core bytes: base / size in 4 KB pages): 0 main 0000-7FFF, 1 sub 0000-7FFF, 2 sound 0000-FFFF
assign rom0_a = {game_cfg[4:0], 12'd0} + {2'd0, ma[14:0]};
assign rom1_a = sl ? {game_cfg[36:32], 12'd0} + {1'b0, aa} : {game_cfg[20:16], 12'd0} + {2'd0, sa[14:0]};
wire   m_rok  = {5'd0, ma[14:12]} < game_cfg[15:8];
wire   s_rok  = {5'd0, sa[14:12]} < game_cfg[31:24];
wire   a_rok  = {4'd0, aa[15:12]} < game_cfg[47:40];

/////////////////////////////  Main CPU: inputs, LS259, MCU interface, watchdog, interrupts  /////////////////////////////

logic [7:0] q259, snd_cmd, m6000;
logic       snd_pend, flip, fg_bank, bg_bank;
logic       m_irq, s_irq;
logic       host_flag, mcu_flag, reset_in, latch_drv;
logic [7:0] host_latch, mcu_latch, pb_last;
logic       vbl_start;

wire [7:0] in_p1  = in_ports[7:0];
wire [7:0] in_p2  = in_ports[15:8];
wire [7:0] in_sys = {in_ports[23:21], in_ports[20] & q259[1], in_ports[19:16]};   // coin 1 locked out while Q1 = 0
wire [7:0] mcu_st = has_mcu ? {2'b00, mcu_flag, ~host_flag, 4'h0} : 8'h00;

logic [2:0] m_rsel;
logic [7:0] m_rconst, m_rdata, s_rdata, a_rdata;
logic       m_rok_q, s_rok_q, a_rok_q;
logic [1:0] s_rsel, a_rsel;
logic [7:0] s_rconst, a_rconst;

always_ff @(posedge clk) begin
    m_rsel   <= 3'd0;
    m_rconst <= 8'h00;
    m_rok_q  <= m_rok;
    if (m_rom) m_rsel <= 3'd1;
    else if (m_ram) m_rsel <= 3'd2;
    else case (ma)
        16'hC000: m_rconst <= in_p1;
        16'hC001: m_rconst <= in_p2;
        16'hC003: m_rconst <= mcu_st;
        16'hC004: m_rconst <= in_sys;
        16'hC005: m_rconst <= in_ports[31:24];
        16'hC006: m_rconst <= in_ports[39:32];
        16'hC007: m_rconst <= in_ports[47:40];
        16'hE000: m_rconst <= has_mcu ? mcu_latch : 8'h00;
        16'hF800: m_rconst <= m6000;
        default: ;
    endcase
    case (m_rsel)
        3'd1:    m_rdata <= m_rok_q ? rom0_d : 8'h00;
        3'd2:    m_rdata <= m_ram_q;
        default: m_rdata <= m_rconst;
    endcase
    s_rsel  <= s_rom ? 2'd1 : s_ram ? 2'd2 : 2'd0;
    s_rok_q <= s_rok;
    case (s_rsel)
        2'd1:    s_rdata <= s_rok_q ? s_rom_q : 8'h00;
        2'd2:    s_rdata <= s_ram_q;
        default: s_rdata <= 8'h00;
    endcase
    a_rsel   <= a_rom ? 2'd1 : a_ram ? 2'd2 : 2'd0;
    a_rok_q  <= a_rok;
    a_rconst <= (aa == 16'h4000) ? snd_cmd : 8'h00;
    case (a_rsel)
        2'd1:    a_rdata <= a_rok_q ? a_rom_q : 8'h00;
        2'd2:    a_rdata <= pr_o[0].a_q;
        default: a_rdata <= a_rconst;
    endcase
end

// LS259 (written by the main and the sub CPU), gfx control, sound command, watchdog, interrupts
localparam logic [27:0] WD_CLKS = 28'd144_000_000;      // 3 s from the last D000 write, armed by the first
logic        wd_arm;
logic [27:0] wd_cnt;

always_ff @(posedge clk) begin
    wd_fire <= 1'b0;
    if (brst) begin
        q259     <= 8'h00;
        flip     <= 1'b0;
        fg_bank  <= 1'b0;
        bg_bank  <= 1'b0;
        snd_cmd  <= 8'h00;
        snd_pend <= 1'b0;
        m6000    <= 8'h00;
        m_irq    <= 1'b0;
        s_irq    <= 1'b0;
        wd_arm   <= 1'b0;
        wd_cnt   <= 28'd0;
    end else begin
        if (m_wstb && m_lat) q259[ma[2:0]] <= mz.dout[0];
        if (s_wstb && s_lat) q259[sa[2:0]] <= sz.dout[0];
        if (m_wstb && m_gfx) begin
            if (ma[1:0] == 2'd0) flip    <= mz.dout[0];
            if (ma[1:0] == 2'd1) fg_bank <= mz.dout[0];
            if (ma[1:0] == 2'd2) bg_bank <= mz.dout[0];
        end
        if (m_wstb && ma == 16'hD800) begin
            snd_cmd  <= mz.dout;
            snd_pend <= 1'b1;
        end
        if (a_rstb && aa == 16'h4000) snd_pend <= 1'b0;
        if (a_wstb && aa == 16'h6000) m6000 <= az.dout;
        if (vbl_start && q259[0]) m_irq <= 1'b1;
        if (vbl_start && q259[4]) s_irq <= 1'b1;
        if (!q259[0]) m_irq <= 1'b0;
        if (!q259[4]) s_irq <= 1'b0;
        if (m_wstb && ma == 16'hD000) begin
            wd_arm <= 1'b1;
            wd_cnt <= WD_CLKS;
        end else if (wd_arm && run) begin
            if (wd_cnt == 28'd1) wd_fire <= 1'b1;
            wd_cnt <= wd_cnt - 28'd1;
        end
    end
end

// REF-APPROX-20261203 begin: the reference model pulses the sound CPU's NMI from a free-running 120 Hz timer (its own
// note: the real rate is about 128-132 a frame, unknown source); here a counter of SND_NMI_CLKS core clocks from the
// board reset, stopped while paused, the pulse held 32 clocks so the T80 sees the edge.
localparam logic [18:0] SND_NMI_CLKS = 19'd400_000;     // 48 MHz / 120 Hz
logic [18:0] nmi_cnt;
logic  [5:0] nmi_hold;
always_ff @(posedge clk) begin
    if (brst) begin
        nmi_cnt  <= 19'd0;
        nmi_hold <= 6'd0;
    end else if (run) begin
        nmi_cnt <= (nmi_cnt == SND_NMI_CLKS - 19'd1) ? 19'd0 : nmi_cnt + 19'd1;
        if (nmi_cnt == SND_NMI_CLKS - 19'd1) nmi_hold <= 6'd32;
        else if (nmi_hold != 6'd0) nmi_hold <= nmi_hold - 6'd1;
    end
end
wire snd_nmi = nmi_hold != 6'd0;
// REF-APPROX-20261203 end

wire m_inta = ~mz.m1_n & ~mz.iorq_n & m_irq;
wire s_inta = ~sz.m1_n & ~sz.iorq_n & s_irq;
wire a_inta = ~az.m1_n & ~az.iorq_n & snd_pend;

always_comb begin
    z80pa_0_i         = '0;
    z80pa_0_i.reset_n = ~brst;
    z80pa_0_i.cen_p   = cpu_p;
    z80pa_0_i.cen_n   = cpu_n;
    z80pa_0_i.wait_n  = 1'b1;
    z80pa_0_i.int_n   = ~m_irq;
    z80pa_0_i.nmi_n   = 1'b1;
    z80pa_0_i.busrq_n = 1'b1;
    z80pa_0_i.di      = m_inta ? 8'hFF : (mz.m1_n & ~mz.iorq_n & ~mz.rd_n) ? 8'h00 : m_rdata;
    z80pa_2_i         = '0;
    z80pa_2_i.reset_n = ~(brst | ~q259[5]);
    z80pa_2_i.cen_p   = cpu_p;
    z80pa_2_i.cen_n   = cpu_n;
    z80pa_2_i.wait_n  = 1'b1;
    z80pa_2_i.int_n   = ~s_irq;
    z80pa_2_i.nmi_n   = 1'b1;
    z80pa_2_i.busrq_n = 1'b1;
    z80pa_2_i.di      = s_inta ? 8'hFF : (sz.m1_n & ~sz.iorq_n & ~sz.rd_n) ? 8'h00 : s_rdata;
    z80pa_1_i         = '0;
    z80pa_1_i.reset_n = ~(brst | ~q259[2]);
    z80pa_1_i.cen_p   = cpu_p;
    z80pa_1_i.cen_n   = cpu_n;
    z80pa_1_i.wait_n  = 1'b1;
    z80pa_1_i.int_n   = ~snd_pend;
    z80pa_1_i.nmi_n   = ~snd_nmi;
    z80pa_1_i.busrq_n = 1'b1;
    z80pa_1_i.di      = a_inta ? 8'hFF : (az.m1_n & ~az.iorq_n & ~az.rd_n) ? 8'h00 : a_rdata;
end

/////////////////////////////  Taito 68705 interface (mcu sets)  /////////////////////////////

wire        mcu_rst = brst | ~q259[3] | ~has_mcu;
wire  [7:0] pb_now  = mc68705p3_0_o.pb_out;
wire  [7:0] pa_val  = mc68705p3_0_o.pa_out & (latch_drv ? host_latch : 8'hFF);
logic [7:0] pbl_prev, pbd_prev;

always_ff @(posedge clk) begin
    pbl_prev <= pb_now;
    pbd_prev <= mc68705p3_0_o.pb_ddr;
    if (brst) begin
        host_flag  <= 1'b0;
        mcu_flag   <= 1'b0;
        latch_drv  <= 1'b0;
        host_latch <= 8'hFF;
        mcu_latch  <= 8'hFF;
        pb_last    <= 8'hFF;
        reset_in   <= 1'b1;
    end else begin
        reset_in <= mcu_rst;
        if (mcu_rst) begin
            host_flag <= 1'b0;
            mcu_flag  <= 1'b0;
        end
        if (m_wstb && ma == 16'hE800 && has_mcu) begin
            host_latch <= mz.dout;
            if (!mcu_rst) host_flag <= 1'b1;
        end
        if (m_rstb && ma == 16'hE000 && has_mcu) mcu_flag <= 1'b0;
        // port B write callback (latch value, whenever an output bit or the DDR changes): PB1 high = latch released,
        // rising edge clears the host flag; PB2 low sets the MCU flag, falling edge latches PA
        if (!mcu_rst && (((pb_now ^ pbl_prev) & mc68705p3_0_o.pb_ddr) != 8'd0 || mc68705p3_0_o.pb_ddr != pbd_prev)) begin
            if (pb_now[1]) begin
                latch_drv <= 1'b0;
                if (!pb_last[1]) host_flag <= 1'b0;
            end else begin
                latch_drv <= 1'b1;
            end
            if (!pb_now[2]) begin
                mcu_flag <= 1'b1;
                if (pb_last[2]) mcu_latch <= pa_val;
            end
            pb_last <= pb_now;
        end
    end
end

always_comb begin
    mc68705p3_0_i        = '0;
    mc68705p3_0_i.reset  = mcu_rst;
    mc68705p3_0_i.ce_4m  = c3_ce;
    mc68705p3_0_i.irq_n  = ~host_flag;
    mc68705p3_0_i.pa_in  = latch_drv ? host_latch : 8'hFF;
    mc68705p3_0_i.pb_in  = 8'hFF;
    mc68705p3_0_i.pc_in  = {2'b11, ~mcu_flag, host_flag};
end

/////////////////////////////  Sound: SN76489A x 2  /////////////////////////////

always_comb begin
    sn_0_i      = '0;
    sn_0_i.rst  = brst;
    sn_0_i.ce   = c3_ce;
    sn_0_i.din  = az.dout;
    sn_0_i.wr_n = ~a_wrc;
    sn_0_i.cs_n = ~(aa == 16'h8000);
    sn_1_i      = sn_0_i;
    sn_1_i.cs_n = ~(aa == 16'hA000);
end

// both chips x 0.80 into one output: (s0 + s1) x 12 (0..24480; level unverified)
wire [11:0] sn_sum = {1'b0, sn_0_o.sound} + {1'b0, sn_1_o.sound};
always_ff @(posedge clk) audio <= $signed({1'b0, sn_sum, 3'b000}) + $signed({2'b00, sn_sum, 2'b00});

/////////////////////////////  Video  /////////////////////////////

logic [13:0] vr_a;
logic  [8:0] sb_wa, sb_ra;
logic  [7:0] sb_wd, lb_wd;
logic        sb_we, lb_we;
logic  [9:0] lb_wa, lb_ra;

retofinv_video video
(
    .clk(clk), .reset(reset || vhold != 14'd0), .pix_ce(pix_ce),
    .flip(flip), .fg_bank(fg_bank), .bg_bank(bg_bank), .boot_cl(boot_cl), .out_flip(crt_flip),
    .h_adj(h_adj), .v_adj(v_adj), .vbl_start(vbl_start),
    .video_r(video_r), .video_g(video_g), .video_b(video_b), .video_hs(video_hs), .video_vs(video_vs),
    .video_hblank(video_hblank), .video_vblank(video_vblank),
    .vr_a(vr_a), .vr_q(pr_o[1].b_q),
    .sb_wa(sb_wa), .sb_wd(sb_wd), .sb_we(sb_we), .sb_ra(sb_ra), .sb_q(pr_o[7].b_q),
    .lb_wa(lb_wa), .lb_wd(lb_wd), .lb_we(lb_we), .lb_ra(lb_ra), .lb_q(pr_o[6].b_q),
    .v0_a(vs0_a), .v0_q(vs0_d), .v1_a(vs1_a), .v1_q(vs1_d), .prom_a(rom2_a), .prom_d(rom2_d)
);

/////////////////////////////  RAM pool, hiscore  /////////////////////////////

wire hs_ram = hs_address[15:13] == 3'b100 || hs_address[15:11] == 5'b10100;
logic hs_sel;

always_comb begin
    pr_i = '0;
    // 0: sound RAM 2000-27FF
    pr_i[0].a_addr = {5'd0, aa[10:0]};
    pr_i[0].a_d    = az.dout;
    pr_i[0].a_we   = a_wstb && a_ram;
    // 1: 8000-A7FF, offset = address - 8000 (A: main in even clocks, sub in odd clocks; hiscore while paused)
    pr_i[1].a_addr = sl ? {2'd0, s_off[13:0]} : {2'd0, m_off[13:0]};
    pr_i[1].a_d    = sl ? sz.dout : mz.dout;
    pr_i[1].a_we   = sl ? s_wp : m_wp;
    if (pause) begin
        pr_i[1].a_addr = hs_address - 16'h8000;
        pr_i[1].a_d    = hs_data_in;
        pr_i[1].a_we   = hs_write && hs_ram;
    end
    pr_i[1].b_addr = {2'd0, vr_a};
    // 6: pixel line buffer (two lines of 512), 7: sprite line buffer
    pr_i[6].a_addr = {6'd0, lb_wa};
    pr_i[6].a_d    = lb_wd;
    pr_i[6].a_we   = lb_we;
    pr_i[6].b_addr = {6'd0, lb_ra};
    pr_i[7].a_addr = {7'd0, sb_wa};
    pr_i[7].a_d    = sb_wd;
    pr_i[7].a_we   = sb_we;
    pr_i[7].b_addr = {7'd0, sb_ra};
end

always_ff @(posedge clk) hs_sel <= hs_ram;
assign hs_data_out = hs_sel ? pr_o[1].a_q : 8'h00;

wire unused_board = &{1'b0, game_flags2[7:2], game_cfg[127:48], pr_o[0].b_q, pr_o[1].b_q & 8'd0, pr_o[2], pr_o[3],
                      pr_o[4], pr_o[5], pr_o[6].a_q, pr_o[7].a_q, pr_o[8], mz.rfsh_n, mz.busak_n, mz.inte, sz.rfsh_n,
                      sz.busak_n, sz.inte, az.rfsh_n, az.busak_n, az.inte, mc68705p3_0_o.pa_latch_out,
                      mc68705p3_0_o.pa_wr_stb, mc68705p3_0_o.pc_out, mc68705p3_0_o.pc_ddr, sn_0_o.ready,
                      sn_1_o.ready, game_cfg[7:5], game_cfg[23:21], game_cfg[39:37], reset_in, m_off[15:14],
                      s_off[15:14]};

endmodule
