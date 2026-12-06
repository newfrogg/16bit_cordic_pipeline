//-----------------------------------------------------------------------------
// cordic_rot_stage : ONE rotation-mode CORDIC micro-rotation (combinational)
//
// Residual-angle form: z is the angle still to be rotated.
//   z >= 0 : rotate +atan(2^-i):  x' = x - (y>>>i)  y' = y + (x>>>i)  z' = z - atan
//   z <  0 : rotate -atan(2^-i):  x' = x + (y>>>i)  y' = y - (x>>>i)  z' = z + atan
// Shared by the FSM (cordic_sin_cos) and pipelined versions so all use the
// identical rotation-mode arithmetic. Only the sign of z is tested (no
// z0-racc subtract, no z0 carried per stage).
//-----------------------------------------------------------------------------
`timescale 1ns/1ps
 
module cordic_rot_stage
#(
  parameter int XW = 22,   // x/y width
  parameter int ZW = 22    // angle width
)
(
  input  logic signed [XW-1:0] x_in,
  input  logic signed [XW-1:0] y_in,
  input  logic signed [ZW-1:0] z_in,
  input  logic        [3:0]    shift,     // iteration index i
  input  logic signed [ZW-1:0] atan_val,  // atan(2^-i) in the angle unit
  output logic signed [XW-1:0] x_out,
  output logic signed [XW-1:0] y_out,
  output logic signed [ZW-1:0] z_out
);
 
  logic signed [XW-1:0] x_sh, y_sh;
 
  assign x_sh = x_in >>> shift;
  assign y_sh = y_in >>> shift;
 
  always_comb
    if (!z_in[ZW-1])
      begin
        x_out = x_in - y_sh;
        y_out = y_in + x_sh;
        z_out = z_in - atan_val;
      end
    else
      begin
        x_out = x_in + y_sh;
        y_out = y_in - x_sh;
        z_out = z_in + atan_val;
      end
 
endmodule

