//-----------------------------------------------------------------------------
// cordic_pipeline : pipelined rotation-mode CORDIC sin/cos
// (radians in, 16-bit by default), pipeline depth selectable with PIPE_STEP.
//
// phi_in : signed Q(PHI_INT+1).ANG_FRAC   (default Q3.13, +-4 rad, 16 bits)
// cos/sin: signed Q(WIDTH-FRAC).FRAC      (default Q2.14, 16 bits)
//
// One new angle per clock; result LATENCY = STAGES + 5 cycles later with
//   STAGES = ceil(ITERATIONS / PIPE_STEP)
//
// Stage 0 : input register
// Stage A1: normalization comparators + correction select (cordic_angle_norm_pipe)
// Stage A2: normalization subtract -> t_q
// Stage B + STAGES : cordic_core_pipe (quadrant init, then ITERATIONS rotations,
//           a register after every PIPE_STEP rotations)
// Stage O : round the GUARD extra LSBs and register the outputs (these flops
//           drive only the output ports)
// Internal X/Y carry GUARD extra LSBs; the angle path uses FRAC+GUARD fraction
// bits (requires FRAC+GUARD >= ANG_FRAC). Only valid bits are reset.
//-----------------------------------------------------------------------------
`timescale 1ns/1ps
 
module cordic_pipeline
#(
  parameter int WIDTH      = 16,  // sin/cos width (needs WIDTH >= FRAC+2)
  parameter int FRAC       = 14,  // sin/cos fractional bits
  parameter int ANG_FRAC   = 13,  // phi_in fractional bits
  parameter int PHI_INT    = 2,   // phi_in range +-2^PHI_INT rad (2 -> +-4 rad, covers +-PI)
  parameter int ITERATIONS = 14,  // 1..16
  parameter int PIPE_STEP  = 1,   // rotations per pipeline stage, 1..ITERATIONS
  parameter int GUARD      = 2    // extra internal LSBs on X/Y and angle
)
(
  input  logic                              clk,
  input  logic                              rst_n,      // synchronous, active-low
  input  logic                              valid_in,
  input  logic signed [PHI_INT+ANG_FRAC:0]  phi_in,
 
  output logic                              valid_out,
  output logic signed [WIDTH-1:0]           cos_out,
  output logic signed [WIDTH-1:0]           sin_out
);
 
  import cordic_pkg::*;
 
  localparam int IN_W    = PHI_INT + ANG_FRAC + 1;
  localparam int XW      = WIDTH + GUARD;
  localparam int ZF      = FRAC + GUARD;
  localparam int ZW      = ZF + 4;
  localparam int SHL     = ZF - ANG_FRAC;
  localparam int INS_W   = IN_W + SHL;
  localparam int K_MAX   = $rtoi(2.0 ** PHI_INT / (2.0 * PI)) + 1;
  localparam int STAGES  = (ITERATIONS + PIPE_STEP - 1) / PIPE_STEP;
  localparam int LATENCY = STAGES + 5;
 
  localparam logic signed [ZW-1:0] PIO2 = ZW'(fix(PI / 2.0, ZF));
  localparam logic signed [XW-1:0] GAIN = XW'(fix(inv_gain(ITERATIONS), ZF));
  localparam logic signed [XW-1:0] RND  = XW'((1 << GUARD) >> 1);
 
  function automatic logic [16*ZW-1:0] build_atan ();
    for (int i = 0; i < 16; i++)
      build_atan[i*ZW +: ZW] = $unsigned(ZW'(fix(atan_rad(i), ZF)));
  endfunction
  localparam logic [16*ZW-1:0] ATAN_VEC = build_atan();
 
  logic [LATENCY-1:0] v_q;
  always_ff @(posedge clk)
    if (!rst_n) v_q <= '0;
    else        v_q <= {v_q[LATENCY-2:0], valid_in};
 
  logic signed [IN_W-1:0] phi_q;
  always_ff @(posedge clk)
    phi_q <= phi_in;
 
  logic signed [INS_W-1:0] phi_s;
  assign phi_s = INS_W'(phi_q) <<< SHL;
 
  logic signed [ZW-1:0] t_n, t_q;
  cordic_angle_norm_pipe #(.IN_W(INS_W), .OUT_W(ZW), .FRAC(ZF), .K_MAX(K_MAX), .HALF_TURN(PI)) u_norm (
    .clk     (clk),
    .ang_in  (phi_s),
    .ang_out (t_n)
  );
  always_ff @(posedge clk)
    t_q <= t_n;
 
  logic signed [XW-1:0] x_f, y_f;
  cordic_core_pipe #(
    .XW         (XW),
    .ZW         (ZW),
    .ITERATIONS (ITERATIONS),
    .PIPE_STEP  (PIPE_STEP),
    .GAIN       (GAIN),
    .QUAD       (PIO2),
    .ATAN_VEC   (ATAN_VEC)
  ) u_core (
    .clk (clk),
    .t_q (t_q),
    .x_f (x_f),
    .y_f (y_f)
  );
 
  logic signed [XW-1:0] x_r, y_r;
  assign x_r = (x_f + RND) >>> GUARD;
  assign y_r = (y_f + RND) >>> GUARD;
 
  always_ff @(posedge clk)
    begin
      cos_out <= $signed(x_r[WIDTH-1:0]);
      sin_out <= $signed(y_r[WIDTH-1:0]);
    end
 
  assign valid_out = v_q[LATENCY-1];
 
endmodule

