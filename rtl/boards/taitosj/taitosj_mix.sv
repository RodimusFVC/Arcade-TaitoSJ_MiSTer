//============================================================================
//  taitosj_mix - Taito SJ sound output: the four AY-3-8910 outputs (IC53 three channels with its own mixing
//  resistors, IC51 / IC49 / IC50 tied outputs), the 8-bit R-2R DAC with the 7416 + 8-resistor volume ladder, SOUND STOP
//  Copyright (C) 2026 Rodimus
//  Based on MAME taitosj.cpp (Nicola Salmoria, BSD-3-Clause)
//
//  Inputs are the AY output values (1.0 = 32768). Gains: IC53 0.15 per channel, IC51 0.5, IC49 0.5, IC50 1.0,
//  DAC 0.15 with its range set by the volume ladder. audio = 32768 x the sum, clipped. No multipliers: the constant
//  gains are shift-adds, the DAC x volume product a sum of shifted terms.
//============================================================================

module taitosj_mix
(
    input  logic               clk,
    input  logic               rst,
    input  logic               snd_on,      // D50E bit 1
    input  logic [2:0][15:0]   ch53,        // IC53 channels A / B / C
    input  logic       [17:0]  mix51,       // IC51 tied output
    input  logic       [17:0]  mix49,       // IC49
    input  logic       [17:0]  mix50,       // IC50
    input  logic        [7:0]  dac_data,    // IC51 port A
    input  logic        [7:0]  dac_vol,     // IC51 port B (through the 7416)
    output logic signed [15:0] audio
);

// volume ladder 680K / 330K / 150K / 82K / 39K / 20K / 10K / 4.7K driven from 3.4 V by the inverted port B bits,
// x 9637 / 32768 (the ladder node's output gain) x 0.15 (DAC gain), 2^20 = 1.0
function automatic [17:0] kvol(input logic [7:0] x);
    kvol = (x[0] ? 18'd562 : 18'd0) + (x[1] ? 18'd1157 : 18'd0) + (x[2] ? 18'd2546 : 18'd0) + (x[3] ? 18'd4658 : 18'd0)
         + (x[4] ? 18'd9794 : 18'd0) + (x[5] ? 18'd19098 : 18'd0) + (x[6] ? 18'd38195 : 18'd0) + (x[7] ? 18'd81266 : 18'd0);
endfunction

logic signed [17:0] s53;                    // IC53 channel sum
logic signed [19:0] tied;                   // 0.5 IC51 + 0.5 IC49 + IC50
logic        [17:0] vv;                     // DAC full-scale level (0.15 x ladder), 2^20 = 1.0
logic         [7:0] dmag;                   // |DAC code - 128|, DAC sign
logic               dneg, on1, on2;
logic signed [31:0] a53;
logic        [25:0] dprod;
logic signed [19:0] tied2;

always_ff @(posedge clk) begin
    s53   <= $signed({{2{ch53[0][15]}}, ch53[0]}) + $signed({{2{ch53[1][15]}}, ch53[1]})
           + $signed({{2{ch53[2][15]}}, ch53[2]});
    tied  <= ($signed({{2{mix51[17]}}, mix51}) >>> 1) + ($signed({{2{mix49[17]}}, mix49}) >>> 1)
           + $signed({{2{mix50[17]}}, mix50});
    vv    <= kvol(~dac_vol);
    dneg  <= !dac_data[7];
    dmag  <= dac_data[7] ? {1'b0, dac_data[6:0]} : 8'd128 - {1'b0, dac_data[6:0]};
    on1   <= snd_on;
end

// 0.15 = 4915 / 32768: x * 4915 = x << 12 + x << 9 + x << 8 + x << 5 + x << 4 + x << 1 + x
wire signed [31:0] x53 = {{14{s53[17]}}, s53};

always_ff @(posedge clk) begin
    a53   <= (x53 <<< 12) + (x53 <<< 9) + (x53 <<< 8) + (x53 <<< 5) + (x53 <<< 4) + (x53 <<< 1) + x53;
    dprod <= (dmag[0] ? {8'd0, vv}       : 26'd0) + (dmag[1] ? {7'd0, vv, 1'b0} : 26'd0)
           + (dmag[2] ? {6'd0, vv, 2'd0} : 26'd0) + (dmag[3] ? {5'd0, vv, 3'd0} : 26'd0)
           + (dmag[4] ? {4'd0, vv, 4'd0} : 26'd0) + (dmag[5] ? {3'd0, vv, 5'd0} : 26'd0)
           + (dmag[6] ? {2'd0, vv, 6'd0} : 26'd0) + (dmag[7] ? {1'd0, vv, 7'd0} : 26'd0);
    tied2 <= tied;
    on2   <= on1;
end

// DAC = level x (code - 128) / 128: product >> 7 (code), >> 5 (2^20 -> 32768)
logic               dneg2;
always_ff @(posedge clk) dneg2 <= dneg;

wire signed [20:0] dac  = dneg2 ? -$signed({1'b0, 6'd0, dprod[25:12]}) : $signed({1'b0, 6'd0, dprod[25:12]});
wire signed [21:0] msum = $signed({{4{a53[31]}}, a53[31:15]}) + $signed({{2{tied2[19]}}, tied2}) + $signed({dac[20], dac});

always_ff @(posedge clk) begin
    if (rst || !on2)               audio <= 16'sd0;
    else if (msum > 22'sd32767)    audio <= 16'sd32767;
    else if (msum < -22'sd32768)   audio <= -16'sd32768;
    else                           audio <= msum[15:0];
end

wire unused_mix = &{1'b0, a53[14:0], dprod[11:0]};

endmodule
