`timescale 1ns/1ps
 
module cordic_angle_norm_pipe
#(
  parameter int  IN_W      = 25,
  parameter int  OUT_W     = 22,
  parameter int  FRAC      = 18,
  parameter int  K_MAX     = 11,
  parameter real HALF_TURN = cordic_pkg::PI
)
(
  input  logic                    clk,
  input  logic signed [IN_W-1:0]  ang_in,
  output logic signed [OUT_W-1:0] ang_out
);
 
  logic signed [OUT_W-1:0] adj_n, adj_q, ang_q;
 
  cordic_norm_sel 
  #
  ( .IN_W(IN_W), 
    .OUT_W(OUT_W), 
    .FRAC(FRAC), 
    .K_MAX(K_MAX), 
    .HALF_TURN(HALF_TURN)
  ) u_sel (
    .ang_in (ang_in),
    .adj    (adj_n)
  );
 
  always_ff @(posedge clk)
  begin
    adj_q <= adj_n;
    ang_q <= OUT_W'(ang_in);
  end
 
  assign ang_out = ang_q - adj_q;
 
endmodule

