//-----------------------------------------------------------------------------
// tb_cordic_compare : accuracy / latency / throughput measurement for the
// pipelined CORDIC (cordic_pipeline) and the FSM baseline
// (cordic_baseline), both built with the same ITERATIONS/GUARD.
//
// Every input code in [-PI, PI] (step STRIDE codes for the pipelined DUT,
// FSM_STRIDE for the FSM) is applied; each output is compared with the ideal
// $cos/$sin of the exact input value. Printed at the end (one line per DUT):
//   RESULT <dut> iter step guard latency cycles_per_result max/rms/bias error
//   in output LSBs (2^-FRAC) and effective bits = -log2(max abs error)
// The same numbers come from model/cordic16_model.py for the same codes.
//
//   xelab ... -generic_top ITER=12 -generic_top GUARD=3 -generic_top PIPE_STEP=2
//
// Timing scheme as in the other testbenches (inputs change mid-cycle, outputs
// are sampled at the rising edge), so it also runs in timing simulation when
// the generics here match the synthesized netlist.
//-----------------------------------------------------------------------------
`timescale 1ns/1ps
 
module tb_cordic_compare
#(
  parameter int ITER       = 14,
  parameter int PIPE_STEP  = 1,
  parameter int GUARD      = 2,
  parameter int STRIDE     = 4,
  parameter int FSM_STRIDE = 16
);
 
  localparam int  WIDTH      = 16;
  localparam int  FRAC       = 14;
  localparam int  ANG_FRAC   = 13;
  localparam int  PHI_INT    = 2;
  localparam int  IN_W       = PHI_INT + ANG_FRAC + 1;
  localparam int  STAGES     = (ITER + PIPE_STEP - 1) / PIPE_STEP;
  localparam int  CLK_PERIOD = 10;
  localparam int  DLY        = CLK_PERIOD / 2;
  localparam real PI         = 3.14159265358979323846;
  localparam real ASCALE     = 2.0 ** ANG_FRAC;
  localparam real OSCALE     = 2.0 ** FRAC;
  localparam int  LIM        = int'($floor(PI * ASCALE));
 
  logic                    clk = 1'b0;
  logic                    rst_n, valid_in, valid_out;
  logic signed [IN_W-1:0]  phi_in;
  logic signed [WIDTH-1:0] cos_p, sin_p;
 
  logic                    start, done;
  logic signed [IN_W-1:0]  phi_f;
  logic signed [WIDTH-1:0] cos_f, sin_f;
 
  cordic_pipeline #(.WIDTH(WIDTH), .FRAC(FRAC), .ANG_FRAC(ANG_FRAC), .PHI_INT(PHI_INT),
                             .ITERATIONS(ITER), .PIPE_STEP(PIPE_STEP), .GUARD(GUARD)) dut_p (
    .clk(clk), .rst_n(rst_n), .valid_in(valid_in), .phi_in(phi_in),
    .valid_out(valid_out), .cos_out(cos_p), .sin_out(sin_p)
  );
 
  cordic_baseline #(.WIDTH(WIDTH), .FRAC(FRAC), .ANG_FRAC(ANG_FRAC), .PHI_INT(PHI_INT),
                   .ITERATIONS(ITER), .GUARD(GUARD)) dut_f (
    .clk(clk), .rst_n(rst_n), .start(start), .phi_in(phi_f),
    .busy(), .done(done), .cos_out(cos_f), .sin_out(sin_f)
  );
 
  always #(CLK_PERIOD/2) clk = ~clk;
 
  initial
    begin
      #200_000_000;
      $display("TB_CORDIC_COMPARE: TIMEOUT");
      $finish;
    end
 
  real mx [2];
  real sq [2];
  real sm [2];
  int  cnt [2];
  int  cyc = 0;
 
  int  p_first_in  = -1;
  int  p_first_out = -1;
  int  p_last_out  = -1;
  int  f_first_start = -1;
  int  f_first_done  = -1;
  int  f_begin = -1;
  int  f_end   = -1;
 
  real exp_q [$];
  real f_ang;
 
  function automatic real rabs (real x);
    return (x < 0.0) ? -x : x;
  endfunction
 
  task automatic acc (int k, real gc, real gs, real ang);
    real e;
    begin
      e = gc - $cos(ang);
      mx[k] = (rabs(e) > mx[k]) ? rabs(e) : mx[k];
      sq[k] += e * e;
      sm[k] += e;
      e = gs - $sin(ang);
      mx[k] = (rabs(e) > mx[k]) ? rabs(e) : mx[k];
      sq[k] += e * e;
      sm[k] += e;
      cnt[k] += 2;
    end
  endtask
 
  task automatic tick;
    begin
      @(posedge clk);
      #(DLY);
    end
  endtask
 
  always @(posedge clk)
    begin
      cyc <= cyc + 1;
      if (valid_in === 1'b1 && p_first_in < 0)
        p_first_in = cyc;
      if (start === 1'b1 && f_first_start < 0)
        f_first_start = cyc;
      if (valid_out === 1'b1)
        begin
          if (p_first_out < 0)
            p_first_out = cyc;
          p_last_out = cyc;
          if (exp_q.size() > 0)
            acc(0, $itor(cos_p) / OSCALE, $itor(sin_p) / OSCALE, exp_q.pop_front());
        end
      if (done === 1'b1)
        begin
          if (f_first_done < 0)
            f_first_done = cyc;
          f_end = cyc;
          acc(1, $itor(cos_f) / OSCALE, $itor(sin_f) / OSCALE, f_ang);
        end
    end
 
  task automatic report (string name, int k, int step, int latency, real cpr);
    real lsb, mxa, rms, bias;
    begin
      lsb  = 1.0 / OSCALE;
      mxa  = mx[k];
      rms  = $sqrt(sq[k] / real'(cnt[k]));
      bias = sm[k] / real'(cnt[k]);
      $display("RESULT %s iter=%0d step=%0d guard=%0d points=%0d latency=%0d cycles_per_result=%0.3f max_err_lsb=%0.3f rms_err_lsb=%0.3f bias_lsb=%0.3f eff_bits=%0.2f",
               name, ITER, step, GUARD, cnt[k] / 2, latency, cpr, mxa / lsb, rms / lsb, bias / lsb, -$ln(mxa) / $ln(2.0));
    end
  endtask
 
  initial
    begin
      mx[0] = 0.0; mx[1] = 0.0;
      sq[0] = 0.0; sq[1] = 0.0;
      sm[0] = 0.0; sm[1] = 0.0;
      cnt[0] = 0;  cnt[1] = 0;
      rst_n    = 1'b0;
      valid_in = 1'b0;
      start    = 1'b0;
      phi_in   = '0;
      phi_f    = '0;
      repeat (3) tick();
      rst_n = 1'b1;
      repeat (2) tick();
 
      for (int c = -LIM; c <= LIM; c += STRIDE)
        begin
          valid_in = 1'b1;
          phi_in   = IN_W'(c);
          exp_q.push_back(real'(c) / ASCALE);
          tick();
        end
      valid_in = 1'b0;
      repeat (STAGES + 12) tick();
 
      f_begin = cyc;
      for (int c = -LIM; c <= LIM; c += FSM_STRIDE)
        begin
          phi_f = IN_W'(c);
          f_ang = real'(c) / ASCALE;
          start = 1'b1;
          tick();
          start = 1'b0;
          while (done !== 1'b1)
            tick();
          tick();
        end
      repeat (4) tick();
 
      report("pipe", 0, PIPE_STEP, p_first_out - p_first_in, real'(p_last_out - p_first_out + 1) / real'(cnt[0] / 2));
      report("fsm",  1, 1,         f_first_done - f_first_start, real'(f_end - f_begin) / real'(cnt[1] / 2));
      $display("TB_CORDIC_COMPARE: DONE");
      $finish;
    end
 
endmodule

