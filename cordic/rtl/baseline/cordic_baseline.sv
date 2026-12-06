//-----------------------------------------------------------------------------
// cordic_baseline : FSM-based (iterative, NOT pipelined) rotation-mode CORDIC
// sin/cos, 16-bit by default. This is the BASELINE the pipelined versions are
// compared against: one rotation stage reused for ITERATIONS cycles.
//
// Same arithmetic, formats and parameters as cordic_pipeline
// (cordic_rot_stage, normalization, GUARD bits, output rounding).
//
// phi_in : signed Q(PHI_INT+1).ANG_FRAC   (default Q3.13, +-4 rad, 16 bits)
// cos/sin: signed Q(WIDTH-FRAC).FRAC      (default Q2.14, 16 bits)
//
// FSM:  IDLE --start--> N1 --> N2 --> N3 --> RUN (ITERATIONS cycles) --> RND --> DONE --> IDLE
//   IDLE : latch phi_in
//   N1   : normalization comparators + correction select (registered)
//   N2   : normalization subtract (registered into t_q)
//   N3   : quadrant pre-rotation, load X/Y/Z (gain 1/K pre-folded into X/Y)
//   RUN  : one micro-rotation per cycle
//   RND  : round the GUARD LSBs into the output registers
//   DONE : done=1 for one cycle, cos_out/sin_out valid (held until the next RND)
// Latency start->done = ITERATIONS+5 cycles, one result every ITERATIONS+6
// cycles. start is ignored unless IDLE.
// Outputs (cos/sin, busy, done) come straight from dedicated registers that
// drive only the output ports. Only FSM state, busy and done are reset.
//-----------------------------------------------------------------------------
`timescale 1ns/1ps
 
module cordic_baseline
#(
  parameter int WIDTH      = 16,  // sin/cos width (needs WIDTH >= FRAC+2)
  parameter int FRAC       = 14,  // sin/cos fractional bits
  parameter int ANG_FRAC   = 13,  // phi_in fractional bits
  parameter int PHI_INT    = 2,   // phi_in range +-2^PHI_INT rad
  parameter int ITERATIONS = 14,  // 1..16
  parameter int GUARD      = 2    // extra internal LSBs on X/Y and angle
)
(
  input  logic                              clk,
  input  logic                              rst_n,    // synchronous, active-low
  input  logic                              start,    // pulse (ignored unless idle)
  input  logic signed [PHI_INT+ANG_FRAC:0]  phi_in,
 
  output logic                              busy,
  output logic                              done,     // 1-cycle pulse
  output logic signed [WIDTH-1:0]           cos_out,
  output logic signed [WIDTH-1:0]           sin_out
);
 
  import cordic_pkg::*;
 
  localparam int IN_W  = PHI_INT + ANG_FRAC + 1;
  localparam int XW    = WIDTH + GUARD;
  localparam int ZF    = FRAC + GUARD;
  localparam int ZW    = ZF + 4;
  localparam int SHL   = ZF - ANG_FRAC;
  localparam int INS_W = IN_W + SHL;
  localparam int K_MAX = $rtoi(2.0 ** PHI_INT / (2.0 * PI)) + 1;
 
  localparam logic signed [ZW-1:0] PIO2 = ZW'(fix(PI / 2.0, ZF));
  localparam logic signed [XW-1:0] GAIN = XW'(fix(inv_gain(ITERATIONS), ZF));
  localparam logic signed [XW-1:0] RND  = XW'((1 << GUARD) >> 1);
 
  function automatic logic [16*ZW-1:0] build_atan ();
    for (int i = 0; i < 16; i++)
      build_atan[i*ZW +: ZW] = $unsigned(ZW'(fix(atan_rad(i), ZF)));
  endfunction
  localparam logic [16*ZW-1:0] ATAN_VEC = build_atan();
  localparam logic [3:0]       LAST_L   = 4'(ITERATIONS-1);
 
  typedef enum logic [2:0] {ST_IDLE, ST_N1, ST_N2, ST_N3, ST_RUN, ST_RND, ST_DONE} state_t;
  state_t state;
 
  logic signed [IN_W-1:0]  phi_q;
  logic signed [INS_W-1:0] phi_s;
  logic signed [XW-1:0]    x_q, y_q, x_n, y_n, x_r, y_r;
  logic signed [ZW-1:0]    z_q, z_n, t_n, t_q, atan_cur;
  logic        [3:0]       l_cnt;
  logic                    busy_q, done_q;
 
  assign phi_s = INS_W'(phi_q) <<< SHL;
 
  cordic_angle_norm_pipe #(.IN_W(INS_W), .OUT_W(ZW), .FRAC(ZF), .K_MAX(K_MAX), .HALF_TURN(PI)) u_norm (
    .clk     (clk),
    .ang_in  (phi_s),
    .ang_out (t_n)
  );
 
  assign atan_cur = $signed(ATAN_VEC[int'(l_cnt)*ZW +: ZW]);
 
  cordic_rot_stage #(.XW(XW), .ZW(ZW)) u_stage (
    .x_in     (x_q),
    .y_in     (y_q),
    .z_in     (z_q),
    .shift    (l_cnt),
    .atan_val (atan_cur),
    .x_out    (x_n),
    .y_out    (y_n),
    .z_out    (z_n)
  );
 
  assign x_r = (x_q + RND) >>> GUARD;
  assign y_r = (y_q + RND) >>> GUARD;
 
  always_ff @(posedge clk)
    if (!rst_n)
      state <= ST_IDLE;
    else
      case (state)
        ST_IDLE: if (start)                          state <= ST_N1;
        ST_N1:                                       state <= ST_N2;
        ST_N2:                                       state <= ST_N3;
        ST_N3:                                       state <= ST_RUN;
        ST_RUN:  if (l_cnt == LAST_L)                state <= ST_RND;
        ST_RND:                                      state <= ST_DONE;
        ST_DONE:                                     state <= ST_IDLE;
        default:                                     state <= ST_IDLE;
      endcase
 
  always_ff @(posedge clk)
    t_q <= t_n;
 
  always_ff @(posedge clk)
    case (state)
      ST_IDLE:
        if (start)
          phi_q <= phi_in;
 
      ST_N3:
        begin
          l_cnt <= '0;
          if (t_q > PIO2)
            begin
              x_q <= '0;
              y_q <= GAIN;
              z_q <= t_q - PIO2;
            end
          else if (t_q < -PIO2)
            begin
              x_q <= '0;
              y_q <= -GAIN;
              z_q <= t_q + PIO2;
            end
          else
            begin
              x_q <= GAIN;
              y_q <= '0;
              z_q <= t_q;
            end
        end
 
      ST_RUN:
        begin
          x_q   <= x_n;
          y_q   <= y_n;
          z_q   <= z_n;
          l_cnt <= l_cnt + 4'd1;
        end
 
      ST_RND:
        begin
          cos_out <= $signed(x_r[WIDTH-1:0]);
          sin_out <= $signed(y_r[WIDTH-1:0]);
        end
 
      ST_N1, ST_N2, ST_DONE: ;
      default: ;
    endcase
 
  always_ff @(posedge clk)
    if (!rst_n)
      begin
        busy_q <= 1'b0;
        done_q <= 1'b0;
      end
    else
      begin
        busy_q <= (state == ST_IDLE) ? start : (state != ST_DONE);
        done_q <= (state == ST_RND);
      end
 
  assign busy = busy_q;
  assign done = done_q;
 
endmodule

