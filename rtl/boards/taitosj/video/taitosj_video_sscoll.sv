//============================================================================
//  taitosj_video_sscoll.sv - Taito SJ video: sprite / sprite collision of one raw line
//  Copyright (C) 2026 Rodimus
//  Based on MAME taitosj_v.cpp (Nicola Salmoria, BSD-3-Clause)
//
//  Raw space = sprite RAM position (x - 1, 240 - y) and the sprite's own flips, no screen flip, no wrap, no clip.
//  The line engine writes one row per sprite slot (slot 0-23 = sprite 00-0F, 18-1F); go then checks all 276 pairs
//  a < b, one per clock. A pair collides when both rows are live, x bit 7 and y bit 7 of the two sprites match
//  (the sign test of the signed-byte distance check) and an opaque pixel of one meets an opaque pixel of the other.
//  The higher slot is marked, except slot 23 (sprite 1F), which marks the lower one.
//============================================================================

module taitosj_video_sscoll
(
    input  logic        clk,
    input  logic        reset,

    input  logic        rs_we,
    input  logic  [4:0] rs_idx,
    input  logic        rs_act,
    input  logic [15:0] rs_mask,
    input  logic  [7:0] rs_sx,
    input  logic        rs_sy7,

    input  logic        go,
    output logic        mark,
    output logic  [4:0] mark_idx
);

(* ramstyle = "logic" *) logic [15:0] msk [24];
(* ramstyle = "logic" *) logic  [7:0] sxr [24];
logic [23:0] act;
logic [23:0] sy7;

logic        run;
logic  [4:0] pa, pb;
logic [15:0] ma, mb;
logic  [7:0] xa, xb;
logic  [8:0] d;
logic  [7:0] nd;
logic        ovl, hit;

always_comb begin
    ma  = msk[pa];
    mb  = msk[pb];
    xa  = sxr[pa];
    xb  = sxr[pb];
    d   = {1'b0, xb} - {1'b0, xa};
    nd  = 8'd0 - d[7:0];
    if (!d[8])
        ovl = (d[7:4] == 4'd0) && (((ma >> d[3:0]) & mb) != 16'd0);
    else
        ovl = (nd[7:4] == 4'd0) && (((mb >> nd[3:0]) & ma) != 16'd0);
    hit = act[pa] && act[pb] && (xa[7] == xb[7]) && (sy7[pa] == sy7[pb]) && ovl;
end

always_ff @(posedge clk) begin
    if (rs_we) begin
        msk[rs_idx] <= rs_mask;
        sxr[rs_idx] <= rs_sx;
        act[rs_idx] <= rs_act;
        sy7[rs_idx] <= rs_sy7;
    end
end

always_ff @(posedge clk) begin
    if (reset) begin
        run      <= 1'b0;
        mark     <= 1'b0;
        mark_idx <= 5'd0;
        pa       <= 5'd0;
        pb       <= 5'd1;
    end else begin
        mark     <= run && hit;
        mark_idx <= (pb == 5'd23) ? pa : pb;
        if (go) begin
            run <= 1'b1;
            pa  <= 5'd0;
            pb  <= 5'd1;
        end else if (run) begin
            if (pb == 5'd23) begin
                if (pa == 5'd22) begin
                    run <= 1'b0;
                    pa  <= 5'd0;
                    pb  <= 5'd1;
                end else begin
                    pa <= pa + 5'd1;
                    pb <= pa + 5'd2;
                end
            end else begin
                pb <= pb + 5'd1;
            end
        end
    end
end

endmodule
