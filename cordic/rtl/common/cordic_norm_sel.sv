//-----------------------------------------------------------------------------
// cordic_norm_sel : combinational correction select for angle normalization.
// K_MAX parallel comparators against +-(2j-1)*HALF_TURN; because the thresholds
// are monotonic the highest exceeded j is picked with a one-hot decode
// (gt[j] & ~gt[j+1]) instead of a K_MAX-deep mux chain, then the constant
// +-2j*HALF_TURN is selected by an AND-OR tree.  adj is returned modulo 2^OUT_W
// (the caller subtracts it from the angle modulo 2^OUT_W).
//-----------------------------------------------------------------------------
`timescale 1ns/1ps
 
module cordic_norm_sel
#(
  parameter int  IN_W      = 25,
  parameter int  OUT_W     = 22,
  parameter int  FRAC      = 18,
  parameter int  K_MAX     = 11,
  parameter real HALF_TURN = cordic_pkg::PI
)
(
  input  logic signed [IN_W-1:0] ang_in,
  output logic signed [OUT_W-1:0] adj
);
 
  localparam int CW = IN_W + 2;
  localparam logic signed [OUT_W-1:0] ZERO = '0;
 
  logic [K_MAX+1:1]  gt, lt;
  logic signed [OUT_W-1:0] term [1:K_MAX];
 
  assign gt[K_MAX+1] = 1'b0;
  assign lt[K_MAX+1] = 1'b0;
 
  genvar j;
  generate
    for (j = 1; j <= K_MAX; j++)
      begin : g_k
        localparam real                  HT   = HALF_TURN * real'(2*j - 1);
        localparam real                  FT   = HALF_TURN * real'(2*j);
        localparam logic signed [CW-1:0] THR  = CW'(cordic_pkg::fix(HT, FRAC));
        localparam logic signed [CW-1:0] NTHR = -THR;
        localparam logic signed [CW-1:0] SUB  = CW'(cordic_pkg::fix(FT, FRAC));
        localparam logic signed [CW-1:0] NSUB = -SUB;
 
        assign gt[j] = (ang_in > THR);
        assign lt[j] = (ang_in < NTHR);
 
        assign term[j] = (gt[j] & ~gt[j+1]) ? OUT_W'(SUB)
                       : (lt[j] & ~lt[j+1]) ? OUT_W'(NSUB)
                       :                      ZERO;
      end
  endgenerate
 
  always_comb
    begin
      adj = '0;
      for (int k = 1; k <= K_MAX; k++)
        adj |= term[k];
    end
 
endmodule

