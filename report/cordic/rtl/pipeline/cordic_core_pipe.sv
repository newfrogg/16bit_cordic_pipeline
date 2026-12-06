//-----------------------------------------------------------------------------
// cordic_core_pipe : rotation-mode CORDIC core with a selectable pipeline depth.
//
// Input : t_q, the angle already normalized to [-HALF_TURN, +HALF_TURN]
//         (angle unit = whatever ATAN_VEC / QUAD are expressed in).
// Stage B (1 register) : quadrant pre-rotation, load X/Y/Z (gain 1/K pre-folded)
// Then ITERATIONS micro-rotations (cordic_rot_stage). A register is placed after
// every PIPE_STEP rotations and after the last one:
//   PIPE_STEP = 1          -> one rotation per stage (deepest pipeline)
//   PIPE_STEP = ITERATIONS -> all rotations in one combinational block
// STAGES = ceil(ITERATIONS / PIPE_STEP), core latency = 1 + STAGES cycles.
// x_f / y_f are registered outputs, still carrying the GUARD extra LSBs.
//-----------------------------------------------------------------------------
`timescale 1ns/1ps
 
module cordic_core_pipe
#(
  parameter int                        XW         = 16,
  parameter int                        ZW         = 20,
  parameter int                        ITERATIONS = 14,   // 1..16
  parameter int                        PIPE_STEP  = 1,    // 1..ITERATIONS
  parameter logic signed [XW-1:0]      GAIN       = '0,   // 1/K in X/Y fixed point
  parameter logic signed [ZW-1:0]      QUAD       = '0,   // quarter turn in the angle unit
  parameter logic [16*ZW-1:0]          ATAN_VEC   = '0    // atan(2^-i) table, ZW bits each
)
(
  input  logic                  clk,
  input  logic signed [ZW-1:0]  t_q,
  output logic signed [XW-1:0]  x_f,
  output logic signed [XW-1:0]  y_f
);
 
  logic signed [XW-1:0] x_s [0:ITERATIONS];
  logic signed [XW-1:0] y_s [0:ITERATIONS];
  logic signed [ZW-1:0] z_s [0:ITERATIONS-1];
 
  always_ff @(posedge clk)
    if (t_q > QUAD)
      begin
        x_s[0] <= '0;
        y_s[0] <= GAIN;
        z_s[0] <= t_q - QUAD;
      end
    else if (t_q < -QUAD)
      begin
        x_s[0] <= '0;
        y_s[0] <= -GAIN;
        z_s[0] <= t_q + QUAD;
      end
    else
      begin
        x_s[0] <= GAIN;
        y_s[0] <= '0;
        z_s[0] <= t_q;
      end
 
  genvar L;
  generate
    for (L = 0; L < ITERATIONS; L++)
      begin : g_it
        localparam bit REG_AFTER = (((L + 1) % PIPE_STEP) == 0) || (L == ITERATIONS - 1);
 
        logic signed [XW-1:0] x_n, y_n;
        logic signed [ZW-1:0] z_n;
 
        cordic_rot_stage #(.XW(XW), .ZW(ZW)) u_stage (
          .x_in     (x_s[L]),
          .y_in     (y_s[L]),
          .z_in     (z_s[L]),
          .shift    (4'(L)),
          .atan_val (ATAN_VEC[L*ZW +: ZW]),
          .x_out    (x_n),
          .y_out    (y_n),
          .z_out    (z_n)
        );
 
        if (REG_AFTER)
          begin : g_reg
            always_ff @(posedge clk)
              begin
                x_s[L+1] <= x_n;
                y_s[L+1] <= y_n;
              end
          end
        else
          begin : g_wire
            assign x_s[L+1] = x_n;
            assign y_s[L+1] = y_n;
          end
 
        if (L < ITERATIONS - 1)
          begin : g_z
            if (REG_AFTER)
              begin : g_zreg
                always_ff @(posedge clk)
                  z_s[L+1] <= z_n;
              end
            else
              begin : g_zwire
                assign z_s[L+1] = z_n;
              end
          end
      end
  endgenerate
 
  assign x_f = x_s[ITERATIONS];
  assign y_f = y_s[ITERATIONS];
 
endmodule

