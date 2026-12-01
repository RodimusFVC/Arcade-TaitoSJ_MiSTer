//============================================================================
//  taitosj_main - Taito SJ CPU board: main Z80 memory map (nomcu / mcu / kikstart), per-set protection, ROM banking,
//  inputs, watchdog, sound command latch side, video control registers and the 68705 security MCU interface
//  Copyright (C) 2026 Rodimus
//  Based on MAME taitosj.cpp, taitosj_m.cpp, taitosj_v.cpp (Nicola Salmoria, BSD-3-Clause)
//  Based on MAME taitosjsec.cpp (Vas Crabb, BSD-3-Clause)
//============================================================================

module taitosj_main
(
    input  logic        clk,
    input  logic        rst,                // board reset: core reset or watchdog
    input  logic        por,                // core reset only (MCU interface power-on state)
    input  logic        cen_p,              // main Z80 4 MHz phases (stopped while paused)
    input  logic        cen_n,
    input  logic        mcu_ce,             // 68705 3 MHz oscillator pulse (stopped while paused)
    input  logic        frz,                // paused: watchdog and bus strobes hold

    input  logic  [7:0] core_byte,          // 0 none, 1 spacecr, 2 alpine, 3 alpinea, 4 junglhbr
    input  logic  [7:0] game_flags2,        // [0] 68705 fitted, [1] Kick Start, [3] IN4 7-4 from the sound CPU
    input  logic [127:0] game_cfg,          // ROM windows: byte 2k base page, byte 2k + 1 size in 4 KB pages
    input  logic [63:0] in_ports,           // IN0 IN1 IN2 IN3 IN4 DSW1 DSW2 DSW3 (byte 0 = IN0)
    input  logic  [5:0] gear_btn,           // {P2 B4 B3 B2, P1 B4 B3 B2}: Kick Start gear switch positions

    output chip_pool_pkg::z80pa_i_t     z_i,
    input  chip_pool_pkg::z80pa_o_t     z_o,
    output chip_pool_pkg::mc68705p3_i_t m_i,
    input  chip_pool_pkg::mc68705p3_o_t m_o,

    output logic        ay_bdir,            // AY IC53 (DSW2 / DSW3 ports)
    output logic        ay_bc1,
    output logic  [7:0] ay_din,
    input  logic  [7:0] ay_dout,

    output logic [16:0] rom_a,
    input  logic  [7:0] rom_d,

    output logic [13:0] ram_a,              // RAM pool port A offset (block 0 work, 1 char + tile, 2 column scroll,
    output logic  [7:0] ram_wd,             //   3 sprite, 4 palette, 5 Kick Start line scroll)
    output logic  [5:0] ram_we,
    input  logic [5:0][7:0] ram_q,

    input  logic        vbl_start,          // one clock at the start of vertical blank (line 240)
    input  logic [3:0][7:0] coll,           // collision registers D400-D403
    output logic        coll_clr,           // one clock: D508 write
    output logic  [7:0] video_mode,         // D600: [0] HINV [1] VINV [2] OBJEX [4-6] layer enables [7] sprites
    output logic  [4:0] video_pri,          // D300
    output logic [5:0][7:0] scroll,         // SPH1 SPV1 SPH2 SPV2 SPH3 SPV3
    output logic [1:0][7:0] colorbank,

    output logic        snd_latch_wr,       // D50B
    output logic        snd_sem_wr,         // D50C
    output logic  [7:0] snd_wd,
    input  logic  [3:0] in4_hi,             // AY IC49 port A bits 7-4
    output logic        snd_on,             // D50E bit 1 (SOUND STOP when 0)
    output logic        coin_lock,          // D50E bit 0 low, sampled at the start of vblank: coin inputs blocked

    output logic        wd_fire             // one clock: watchdog expired
);

wire has_mcu = game_flags2[0];
wire kik     = game_flags2[1];
wire in4_snd = game_flags2[3];
wire p_spacecr = core_byte == 8'd1;
wire p_alpine  = core_byte == 8'd2;
wire p_alpinea = core_byte == 8'd3;
wire p_jhbr    = core_byte == 8'd4;

logic        irq, lock_n;
logic  [7:0] wd_cnt;
logic  [7:0] rdata_q;
logic  [7:0] mb_rdata;
logic        mb_rdone;
logic [15:0] gfx_ptr;
logic        bank;
logic  [1:0] gear1, gear2;
logic  [7:0] prot_val;
logic  [7:0] spacecr_val;

/////////////////////////////  Bus masters: main Z80, 68705 through BUSRQ  /////////////////////////////

wire z_busak = ~z_o.busak_n;
wire z_mem   = ~z_o.mreq_n & z_o.busak_n;
wire z_rdc   = z_mem & ~z_o.rd_n;
wire z_wrc   = z_mem & ~z_o.wr_n;
wire z_inta  = ~z_o.m1_n & ~z_o.iorq_n & irq;    // T80pa: IORQ can be low in the first M1 after power-on
wire z_ior   = z_o.m1_n & ~z_o.iorq_n & ~z_o.rd_n;

logic        z_rdc_q, z_wrc_q;
logic [15:0] z_rd_addr;

logic        mb_pend, mb_wr, mb_own;
logic [15:0] mb_addr;
logic  [7:0] mb_data;
logic  [1:0] mb_cnt;

wire [15:0] ba     = mb_own ? mb_addr : z_o.a;
wire        bwr    = mb_own ? (mb_wr && mb_cnt == 2'd0) : (z_wrc && !z_wrc_q);
wire  [7:0] bwd    = mb_own ? mb_data : z_o.dout;
wire        z_rend = z_rdc_q && !z_rdc;
wire        m_rend = mb_own && !mb_wr && mb_cnt == 2'd2;
wire        brend  = z_rend | m_rend;
wire [15:0] brend_a = m_rend ? mb_addr : z_rd_addr;

always_ff @(posedge clk) begin
    if (rst) begin
        z_rdc_q <= 1'b0;
        z_wrc_q <= 1'b0;
    end else begin
        z_rdc_q <= z_rdc;
        z_wrc_q <= z_wrc;
        if (z_rdc && !z_rdc_q) z_rd_addr <= z_o.a;
    end
end

/////////////////////////////  Address decode  /////////////////////////////

wire a_rom0  = ba[15:13] < 3'd3;                         // 0000-5FFF
wire a_bank  = ba[15:13] == 3'd3;                        // 6000-7FFF
wire a_rom1  = ba[15:13] == 3'd7;                        // E000-FFFF
wire a_wram  = ba[15:11] == 5'b10000;                    // 8000-87FF
wire a_mcu   = ba[15:11] == 5'b10001;                    // 8800-8FFF
wire a_kcol  = ba[15:8] == 8'h8A && ba[7:0] < 8'h60;     // 8A00-8A5F (kikstart)
wire a_char  = ba[15:12] == 4'h9 || ba[15:13] == 3'b101; // 9000-BFFF
wire a_tile  = ba[15:12] == 4'hC;                        // C000-CFFF
wire a_d0    = ba[15:8] == 8'hD0;
wire a_d1    = ba[15:8] == 8'hD1;
wire a_d2    = ba[15:8] == 8'hD2;
wire a_d3    = ba[15:8] == 8'hD3;
wire a_d4    = ba[15:8] == 8'hD4;
wire a_d5    = ba[15:8] == 8'hD5;
wire a_d6    = ba[15:8] == 8'hD6;
wire a_lscr  = ba[15:11] == 5'b11011;                    // D800-DFFF (kikstart)
wire lo0     = ba[7:4] == 4'h0;                          // kikstart: no mirrors on D3xx-D6xx registers
wire [3:0] rn = ba[3:0];

/////////////////////////////  ROM windows  /////////////////////////////

logic [2:0]  rw_k;
logic [15:0] rw_off;

always_comb begin
    rw_k   = 3'd0;
    rw_off = ba;
    if (a_d4 && rn[3:2] == 2'b01) begin
        rw_k   = 3'd4;
        rw_off = gfx_ptr;
    end else if (a_rom1) begin
        rw_k   = 3'd1;
        rw_off = {3'd0, ba[12:0]};
    end else if (a_bank && bank) begin
        rw_k   = 3'd2;
        rw_off = {3'd0, ba[12:0]};
    end
end

wire  [7:0] rw_base = game_cfg[{rw_k, 1'b0} * 8 +: 8];
wire  [7:0] rw_size = game_cfg[{rw_k, 1'b1} * 8 +: 8];
wire        rw_ok   = {4'd0, rw_off[15:12]} < rw_size && !(rw_k == 3'd4 && gfx_ptr[15]);
assign rom_a = {rw_base[4:0], 12'd0} + {1'b0, rw_off};

/////////////////////////////  RAM pool port A  /////////////////////////////

wire [15:0] boff = ba - 16'h9000;
wire        mw_char = bwr && a_char;
always_comb begin
    ram_a  = 14'd0;
    ram_we = 6'd0;
    ram_wd = (mw_char && p_jhbr) ? bwd ^ 8'hFC : bwd;
    if (a_wram) begin
        ram_a     = {3'd0, ba[10:0]};
        ram_we[0] = bwr;
    end else if (a_char || a_tile) begin
        ram_a     = boff[13:0];
        ram_we[1] = bwr;
    end else if (kik ? a_kcol : a_d0) begin
        ram_a     = {6'd0, ba[7:0]};
        ram_we[2] = bwr;
    end else if (a_d1) begin
        ram_a     = {6'd0, ba[7:0]};
        ram_we[3] = bwr;
    end else if (a_d2 && (!kik || !ba[7])) begin
        ram_a     = {7'd0, ba[6:0]};
        ram_we[4] = bwr;
    end else if (kik && a_lscr) begin
        ram_a     = {3'd0, ba[10:0]};
        ram_we[5] = bwr;
    end
end

/////////////////////////////  68705 interface (taitosjsec)  /////////////////////////////

logic [15:0] m_addr;
logic  [7:0] m_mcu_data, m_host_data, m_read_data, m_pa_val, m_pb_val;
logic        m_zaccept, m_zready, m_irq;
logic  [7:0] pa_prev, pb_prev, pbddr_prev;

wire [7:0] bus_val = (m_pb_val[1] ? 8'hFF : m_host_data) & m_pa_val & ((z_busak && !m_pb_val[5]) ? m_read_data : 8'hFF);

wire [7:0] pb_new  = m_o.pb_out;
wire       pa_ev   = has_mcu && !rst && m_o.pa_out != pa_prev;
wire       pb_ev   = has_mcu && !rst && (((pb_new ^ pb_prev) & m_o.pb_ddr) != 8'd0 || m_o.pb_ddr != pbddr_prev);
wire [7:0] pb_diff = m_pb_val ^ pb_new;
wire       pb_wr   = pb_diff[4] && !pb_new[4];
wire       pb_rd   = pb_diff[5] && !pb_new[5];
wire       pb_inc  = (pb_diff[4] && pb_new[4] && pb_new[5]) || (pb_diff[5] && pb_new[5] && pb_new[4]);
wire [7:0] pa_bus  = (m_pb_val[1] ? 8'hFF : m_host_data) & m_o.pa_out & ((z_busak && !m_pb_val[5]) ? m_read_data : 8'hFF);

wire z_mcu_rd = brend && !m_rend && has_mcu && brend_a[15:11] == 5'b10001 && !brend_a[0] && (!kik || brend_a[10:1] == 10'd0);
wire z_mcu_wr = bwr && !mb_own && has_mcu && a_mcu && !ba[0] && (!kik || ba[10:1] == 10'd0);

always_ff @(posedge clk) begin
    if (por) begin
        m_addr      <= 16'hFFFF;
        m_mcu_data  <= 8'hFF;
        m_host_data <= 8'hFF;
        m_read_data <= 8'hFF;
        m_pa_val    <= 8'h00;
        m_pb_val    <= 8'hFF;
        pa_prev     <= 8'hFF;
        pb_prev     <= 8'h00;
        pbddr_prev  <= 8'h00;
    end else begin
        pa_prev    <= m_o.pa_out;
        pb_prev    <= pb_new;
        pbddr_prev <= m_o.pb_ddr;
        if (rst) m_pa_val <= 8'hFF;                 // 68705 reset clears DDRA: port A floats high
        if (pa_ev) begin
            m_pa_val <= m_o.pa_out;
            if (!m_pb_val[6]) m_addr[7:0] <= pa_bus;
        end else if (pb_ev) begin
            if (pb_diff[2] && pb_new[2]) m_mcu_data <= bus_val;
            if (!pb_new[6])  m_addr[7:0] <= bus_val;
            else if (pb_inc) m_addr[7:0] <= m_addr[7:0] + 8'd1;
            if (!pb_new[7])  m_addr[15:8] <= bus_val;
            m_pb_val <= pb_new;
        end
        if (z_mcu_wr) m_host_data <= bwd;
        if (mb_rdone) m_read_data <= mb_rdata;
    end
    if (rst) begin
        m_zaccept <= 1'b1;
        m_zready  <= 1'b0;
        m_irq     <= 1'b0;
    end else begin
        if (z_mcu_rd) m_zaccept <= 1'b1;
        if (pb_ev && pb_diff[2] && pb_new[2]) m_zaccept <= 1'b0;
        if (pb_ev && pb_diff[1] && pb_new[1]) begin
            m_zready <= 1'b0;
            m_irq    <= 1'b0;
        end
        if (z_mcu_wr) begin
            m_zready <= 1'b1;
            m_irq    <= 1'b1;
        end
    end
end

// 68705 accesses to Z80 memory (68WRITE / 68READ edges) run on the main bus while the Z80 grants it
always_ff @(posedge clk) begin
    mb_rdone <= 1'b0;
    if (rst) begin
        mb_pend <= 1'b0;
        mb_own  <= 1'b0;
        mb_cnt  <= 2'd0;
    end else begin
        if (pb_ev && (pb_wr || pb_rd)) begin
            mb_pend <= 1'b1;
            mb_wr   <= pb_wr;
            mb_addr <= m_addr;
            mb_data <= bus_val;
        end
        if (mb_own) begin
            mb_cnt <= mb_cnt + 2'd1;
            if (mb_wr || mb_cnt == 2'd2) begin
                mb_own  <= 1'b0;
                mb_pend <= 1'b0;
                if (!mb_wr) begin
                    mb_rdata <= rdata_q;
                    mb_rdone <= 1'b1;
                end
            end
        end else if (mb_pend && z_busak && !frz) begin
            mb_own <= 1'b1;
            mb_cnt <= 2'd0;
        end
    end
end

wire [7:0] mcu_status = {6'd0, ~m_zaccept, ~m_zready};

always_comb begin
    m_i          = '0;
    m_i.reset    = rst | ~has_mcu;
    m_i.ce_4m    = mcu_ce & has_mcu;
    m_i.irq_n    = ~m_irq;
    m_i.pa_in    = bus_val;
    m_i.pb_in    = 8'hFF;
    m_i.pc_in    = {1'b0, ~z_busak, m_zaccept, m_zready};
end

/////////////////////////////  Inputs  /////////////////////////////

wire [7:0] in0 = in_ports[ 7: 0], in1 = in_ports[15: 8], in2 = in_ports[23:16], in3 = in_ports[31:24];
wire [7:0] in4 = in_ports[39:32], dsw1 = in_ports[47:40], dsw2 = in_ports[55:48], dsw3 = in_ports[63:56];

always_ff @(posedge clk) begin
    if (rst) begin
        gear1 <= 2'd2;
        gear2 <= 2'd2;
    end else begin
        if (gear_btn[0]) gear1 <= 2'd2;
        if (gear_btn[1]) gear1 <= 2'd3;
        if (gear_btn[2]) gear1 <= 2'd1;
        if (gear_btn[3]) gear2 <= 2'd2;
        if (gear_btn[4]) gear2 <= 2'd3;
        if (gear_btn[5]) gear2 <= 2'd1;
    end
end

wire       gear_mode = kik && dsw3[3];
wire [7:0] r_in0 = gear_mode ? (in0 | 8'h20) : in0;
wire [7:0] r_in1 = gear_mode ? (in1 | 8'h20) : in1;
wire [7:0] r_in2 = (p_alpine || p_alpinea) ? (in2 | prot_val) : in2;
wire [7:0] r_in3 = gear_mode ? {in3[7:2], gear1} : in3;
wire [7:0] r_in4 = gear_mode ? {in4[7:2], gear2} : (in4_snd ? {in4[7:4] | in4_hi, in4[3:0]} : in4);

/////////////////////////////  Read data  /////////////////////////////

logic [3:0]  rsel;
logic [7:0]  rconst;
logic [2:0]  rram;
logic        rrom_ok;

localparam [3:0] R_CONST = 4'd0, R_ROM = 4'd1, R_RAM = 4'd2, R_AY = 4'd3;

always_ff @(posedge clk) begin
    rsel    <= R_CONST;
    rconst  <= 8'h00;
    rram    <= 3'd0;
    rrom_ok <= rw_ok;
    if (a_rom0 || a_bank || a_rom1) begin
        rsel <= R_ROM;
        if (kik && a_rom1 && ba[12]) rsel <= R_CONST;
    end else if (a_wram) begin
        rsel <= R_RAM; rram <= 3'd0;
    end else if (a_mcu) begin
        if (kik && ba[10:1] != 10'd0) rconst <= 8'h00;
        else if (!has_mcu) rconst <= ba[0] ? 8'hFF : 8'h00;
        else rconst <= ba[0] ? mcu_status : m_mcu_data;
    end else if (a_tile) begin
        rsel <= R_RAM; rram <= 3'd1;
    end else if (a_d0) begin
        if (!kik) begin rsel <= R_RAM; rram <= 3'd2; end
    end else if (a_d1) begin
        rsel <= R_RAM; rram <= 3'd3;
    end else if (a_d2) begin
        if (!kik || !ba[7]) begin rsel <= R_RAM; rram <= 3'd4; end
    end else if (a_d4 && (!kik || lo0 || rn[3])) begin
        case (rn)
            4'h0, 4'h1, 4'h2, 4'h3: rconst <= coll[rn[1:0]];
            4'h4, 4'h5, 4'h6, 4'h7: if (!kik || rn == 4'h4) rsel <= R_ROM;
            4'h8: rconst <= r_in0;
            4'h9: rconst <= r_in1;
            4'hA: rconst <= dsw1;
            4'hB: rconst <= (p_spacecr && ba[7:4] == 4'h8) ? ~spacecr_val : r_in2;
            4'hC: rconst <= r_in3;
            4'hD: rconst <= r_in4;
            4'hE: rconst <= 8'h00;
            4'hF: if (!kik || lo0) rsel <= R_AY;
        endcase
    end else if (kik && a_lscr) begin
        rsel <= R_RAM; rram <= 3'd5;
    end
end

always_ff @(posedge clk) begin
    case (rsel)
        R_ROM:   rdata_q <= rrom_ok ? rom_d : 8'h00;
        R_RAM:   rdata_q <= ram_q[rram];
        R_AY:    rdata_q <= ay_dout;
        default: rdata_q <= rconst;
    endcase
end

always_comb begin
    z_i         = '0;
    z_i.reset_n = ~rst;
    z_i.cen_p   = cen_p;
    z_i.cen_n   = cen_n;
    z_i.wait_n  = 1'b1;
    z_i.int_n   = ~irq;
    z_i.nmi_n   = 1'b1;
    z_i.busrq_n = ~has_mcu | m_pb_val[3];
    z_i.di      = z_inta ? 8'hFF : z_ior ? 8'h00 : rdata_q;
end

/////////////////////////////  Read side effects  /////////////////////////////

wire rs_d4 = brend_a[15:8] == 8'hD4 && (!kik || brend_a[7:4] == 4'h0);

always_ff @(posedge clk) begin
    if (rst) begin
        spacecr_val <= 8'h00;
    end else if (brend) begin
        if (rs_d4 && brend_a[3:2] == 2'b01 && (!kik || brend_a[1:0] == 2'b00)) gfx_ptr <= gfx_ptr + 16'd1;
        if (p_spacecr && brend_a == 16'hD48B) spacecr_val <= ~spacecr_val;
    end
    if (bwr && a_d5 && (!kik || lo0) && rn == 4'h9) gfx_ptr[7:0]  <= bwd;
    if (bwr && a_d5 && (!kik || lo0) && rn == 4'hA) gfx_ptr[15:8] <= bwd;
end

/////////////////////////////  Write registers  /////////////////////////////

wire wr_d5 = bwr && a_d5 && (!kik || lo0);
wire wr_reg_scroll = kik ? (bwr && a_d0 && ba[7:3] == 5'd0 && ba[2:0] >= 3'd2) : (wr_d5 && !rn[3] && rn[2:0] < 3'd6);
wire wr_reg_cbank  = kik ? (bwr && a_d0 && ba[7:1] == 7'd0) : (wr_d5 && rn[3:1] == 3'b011);
wire [2:0] scroll_i = kik ? ba[2:0] - 3'd2 : rn[2:0];

always_ff @(posedge clk) begin
    coll_clr     <= 1'b0;
    snd_latch_wr <= 1'b0;
    snd_sem_wr   <= 1'b0;
    wd_fire      <= 1'b0;
    if (por) begin
        prot_val   <= 8'h00;
        video_mode <= 8'h00;
        video_pri  <= 5'd0;
        scroll     <= '0;
        colorbank  <= '0;
    end
    if (rst) begin
        bank       <= 1'b0;
        snd_on     <= 1'b0;
        lock_n     <= 1'b0;
        coin_lock  <= 1'b1;
        irq        <= 1'b0;
        wd_cnt     <= 8'd128;
    end else begin
        if (wr_reg_scroll) scroll[scroll_i] <= bwd;
        if (wr_reg_cbank) colorbank[ba[0]] <= bwd;
        if (bwr && a_d3 && (!kik || ba[7:0] == 8'h00)) video_pri <= bwd[4:0];
        if (bwr && a_d6 && (!kik || ba[7:0] == 8'h00)) video_mode <= bwd;
        if (wr_d5) begin
            case (rn)
                4'h8: coll_clr <= 1'b1;
                4'hB: snd_latch_wr <= 1'b1;
                4'hC: snd_sem_wr <= 1'b1;
                4'hD: wd_cnt <= 8'd128;
                4'hE: begin
                    bank   <= bwd[7];
                    snd_on <= bwd[1];
                    lock_n <= bwd[0];
                    if (p_alpinea) prot_val <= {2'b00, bwd[7:2]};
                end
                4'hF: if (p_alpine && !kik) begin
                    case (bwd)
                        8'h05:                prot_val <= 8'h18;
                        8'h07, 8'h0C, 8'h0F:  prot_val <= 8'h00;
                        8'h16:                prot_val <= 8'h08;
                        8'h1D:                prot_val <= 8'h18;
                        default:              prot_val <= bwd;
                    endcase
                end
                default: ;
            endcase
        end
        if (vbl_start) coin_lock <= ~lock_n;
        if (vbl_start && !frz) begin
            irq <= 1'b1;
            if (wd_cnt == 8'd1) begin
                wd_fire <= 1'b1;
                wd_cnt  <= 8'd128;
            end else begin
                wd_cnt <= wd_cnt - 8'd1;
            end
        end
        if (z_inta) irq <= 1'b0;
    end
end

assign snd_wd = bwd;

wire unused_main = &{1'b0, game_flags2[7:4], game_flags2[2], z_o.rfsh_n, z_o.inte, m_o.pa_latch_out, m_o.pa_wr_stb,
                     m_o.pc_out, m_o.pc_ddr, rw_base[7:5], boff[15:14], pb_diff[7:6], pb_diff[3], pb_diff[0], dsw2,
                     dsw3[7:4], dsw3[2:0]};

/////////////////////////////  AY IC53  /////////////////////////////

wire a_ay = a_d4 && (!kik || lo0) && rn[3:1] == 3'b111 && !mb_own;
always_comb begin
    ay_din  = bwd;
    ay_bdir = a_ay && z_wrc;
    ay_bc1  = a_ay && ((z_wrc && !rn[0]) || (z_rdc && rn[0]));
end

endmodule
