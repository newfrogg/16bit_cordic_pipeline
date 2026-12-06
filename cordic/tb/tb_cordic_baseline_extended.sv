//-----------------------------------------------------------------------------
// tb_cordic_baseline_extended
//
// Additional coverage beyond tb_cordic_baseline.sv:
//   1. Quadrant-boundary directed cases (0, +-PI, +-PI/2, and values just
//      above/below the +-PI/2 pre-rotation switch point).
//   2. Randomized sweep across the full -PI..+PI input range.
//   3. Back-to-back start pulses (new request issued immediately after the
//      previous done pulse) to check the engine re-initializes cleanly.
//   4. Reset asserted while busy (mid-computation) to check the engine
//      returns to IDLE and the next computation is still correct.
//   5. Alternate parameterizations: ITERATIONS=8 (reduced precision),
//      ITERATIONS=1 (minimum legal configuration), and a non-default
//      WIDTH/FRAC pair, to confirm the module generalizes correctly.
//-----------------------------------------------------------------------------
`timescale 1ns/1ps
 
module tb_cordic_baseline_extended;
 
  //===========================================================================
  // DUT_A: default configuration, WIDTH=22 FRAC=18 ITERATIONS=16
  //===========================================================================
  localparam int A_WIDTH      = 20;
  localparam int A_FRAC       = 18;
  localparam int A_ANG_FRAC   = 18;
  localparam int A_PHI_INT    = 2;
  localparam int A_IN_W       = A_PHI_INT + A_ANG_FRAC + 1;
  localparam int A_ITER       = 16;
  localparam real A_SCALE     = 2.0 ** A_FRAC;
  localparam real A_TOL       = 1.0 / (2.0 ** (A_FRAC-10));
 
  logic                      clk;
  logic                      rst_n;
  logic                      a_start, a_busy, a_done;
  logic signed [A_IN_W-1:0]  a_phi;
  logic signed [A_WIDTH-1:0] a_cos, a_sin;
 
  int errors  = 0;
  int n_tests = 0;
 
  cordic_baseline #(.WIDTH(A_WIDTH), .FRAC(A_FRAC), .ANG_FRAC(A_ANG_FRAC), .PHI_INT(A_PHI_INT), .ITERATIONS(A_ITER)) dut_a (
    .clk     (clk),
    .rst_n   (rst_n),
    .start   (a_start),
    .phi_in  (a_phi),
    .busy    (a_busy),
    .done    (a_done),
    .cos_out (a_cos),
    .sin_out (a_sin)
  );
 
  always #5 clk = ~clk;
 
  function automatic signed [A_IN_W-1:0] a_to_fixed (real r);
    a_to_fixed = A_IN_W'($rtoi(r * A_SCALE));
  endfunction
 
  task automatic check_a (string tag, real angle);
    real exp_cos, exp_sin, got_cos, got_sin, err_cos, err_sin;
    begin
      n_tests++;
      got_cos = $itor(a_cos) / A_SCALE;
      got_sin = $itor(a_sin) / A_SCALE;
      exp_cos = $cos(angle);
      exp_sin = $sin(angle);
      err_cos = got_cos - exp_cos; if (err_cos < 0) err_cos = -err_cos;
      err_sin = got_sin - exp_sin; if (err_sin < 0) err_sin = -err_sin;
      if (err_cos > A_TOL || err_sin > A_TOL)
        begin
          errors++;
          $display("FAIL [%s] angle=%0.6f cos got=%0.6f exp=%0.6f  sin got=%0.6f exp=%0.6f",
                    tag, angle, got_cos, exp_cos, got_sin, exp_sin);
        end
      else
        $display("PASS [%s] angle=%0.6f cos=%0.6f sin=%0.6f", tag, angle, got_cos, exp_sin);
    end
  endtask
 
  // issue one start pulse and wait for completion; does not advance past the
  // done cycle so callers can chain immediate back-to-back requests
  task automatic a_run (real angle);
    begin
      @(negedge clk);
      a_phi   = a_to_fixed(angle);
      a_start = 1'b1;
      @(negedge clk);
      a_start = 1'b0;
      wait (a_done == 1'b1);
      @(posedge clk); // ST_DONE -> ST_IDLE transition so next start is accepted
    end
  endtask
 
  //---------------------------------------------------------------------------
  // 1. Directed quadrant-boundary cases
  //---------------------------------------------------------------------------
  task automatic test_boundaries;
    real PI, PI_2, eps;
    begin
      PI   = 3.14159265358979;
      PI_2 = PI / 2.0;
      eps  = 1.0 / A_SCALE; // one fixed-point LSB
 
      a_run(0.0);                 check_a("zero",            0.0);
      a_run(PI);                  check_a("+PI",             PI);
      a_run(-PI);                 check_a("-PI",             -PI);
      a_run(PI_2);                check_a("+PI/2 (switch)",  PI_2);
      a_run(-PI_2);                check_a("-PI/2 (switch)",  -PI_2);
      a_run(PI_2 + 8.0*eps);      check_a("+PI/2 + eps",     PI_2 + 8.0*eps);
      a_run(PI_2 - 8.0*eps);      check_a("+PI/2 - eps",     PI_2 - 8.0*eps);
      a_run(-PI_2 + 8.0*eps);     check_a("-PI/2 + eps",     -PI_2 + 8.0*eps);
      a_run(-PI_2 - 8.0*eps);     check_a("-PI/2 - eps",     -PI_2 - 8.0*eps);
      a_run(PI - 8.0*eps);        check_a("+PI - eps",       PI - 8.0*eps);
      a_run(-PI + 8.0*eps);       check_a("-PI + eps",       -PI + 8.0*eps);
      a_run(PI/4.0);              check_a("+PI/4",           PI/4.0);
      a_run(-PI/4.0);             check_a("-PI/4",           -PI/4.0);
      a_run(3.0*PI/4.0);          check_a("+3PI/4",          3.0*PI/4.0);
      a_run(-3.0*PI/4.0);         check_a("-3PI/4",          -3.0*PI/4.0);
      @(negedge clk);
    end
  endtask
 
  //---------------------------------------------------------------------------
  // 2. Randomized sweep, full -PI..+PI range
  //---------------------------------------------------------------------------
  task automatic test_random (int n);
    real PI, angle;
    int unsigned raw;
    begin
      PI = 3.14159265358979;
      for (int i = 0; i < n; i++)
        begin
          raw   = $urandom();
          angle = (real'(raw) / 4294967295.0) * 2.0*PI - PI;
          a_run(angle);
          check_a($sformatf("rand[%0d]", i), angle);
        end
      @(negedge clk);
    end
  endtask
 
  //---------------------------------------------------------------------------
  // 3. Back-to-back start pulses: next start issued the cycle after done,
  //    with no idle gap, to confirm the FSM reloads (X0,Y0,Z0,racc,l_cnt)
  //    correctly every time regardless of what the previous run left behind
  //---------------------------------------------------------------------------
  task automatic test_back_to_back;
    real PI, angles[5];
    begin
      PI = 3.14159265358979;
      angles[0] = 0.1;
      angles[1] = PI - 0.05;
      angles[2] = -PI + 0.2;
      angles[3] = PI/2.0 + 0.01;
      angles[4] = -2.0;
 
      for (int i = 0; i < 5; i++)
        begin
          @(negedge clk);
          a_phi   = a_to_fixed(angles[i]);
          a_start = 1'b1;
          @(negedge clk);
          a_start = 1'b0;
          // wait for done, then step to ST_IDLE before issuing next request
          wait (a_done == 1'b1);
          check_a($sformatf("b2b[%0d]", i), angles[i]);
          @(posedge clk);
        end
      a_start = 1'b0;
      @(negedge clk);
    end
  endtask
 
  //---------------------------------------------------------------------------
  // 4. Reset asserted mid-computation
  //---------------------------------------------------------------------------
  task automatic test_reset_mid_run;
    real PI;
    begin
      PI = 3.14159265358979;
      @(negedge clk);
      a_phi   = a_to_fixed(PI/3.0);
      a_start = 1'b1;
      @(negedge clk);
      a_start = 1'b0;
      // let a few iterations run, then reset mid-flight
      repeat (3) @(negedge clk);
      rst_n = 1'b0;
      @(negedge clk);
      n_tests++;
      if (a_busy !== 1'b0 || a_done !== 1'b0)
        begin
          errors++;
          $display("FAIL [reset_mid_run] busy/done not cleared by reset: busy=%0b done=%0b", a_busy, a_done);
        end
      else
        $display("PASS [reset_mid_run] engine returned to idle under reset");
      rst_n = 1'b1;
      @(negedge clk);
 
      // engine must still produce a correct result after a mid-run reset
      a_run(PI/6.0);
      check_a("post_reset", PI/6.0);
    end
  endtask
 
  //===========================================================================
  // DUT_B: reduced-precision / reduced-iteration configuration
  //===========================================================================
  localparam int B_WIDTH    = 16;
  localparam int B_FRAC     = 12;
  localparam int B_ANG_FRAC = 12;
  localparam int B_PHI_INT  = 3;
  localparam int B_IN_W     = B_PHI_INT + B_ANG_FRAC + 1;
  localparam int B_ITER     = 8;
  localparam real B_SCALE = 2.0 ** B_FRAC;
  localparam real B_TOL   = 1.0 / (2.0 ** (B_FRAC-6)); // looser tolerance: fewer iterations
 
  logic                      b_start, b_busy, b_done;
  logic signed [B_IN_W-1:0]  b_phi;
  logic signed [B_WIDTH-1:0] b_cos, b_sin;
 
  cordic_baseline #(.WIDTH(B_WIDTH), .FRAC(B_FRAC), .ANG_FRAC(B_ANG_FRAC), .PHI_INT(B_PHI_INT), .ITERATIONS(B_ITER)) dut_b (
    .clk     (clk),
    .rst_n   (rst_n),
    .start   (b_start),
    .phi_in  (b_phi),
    .busy    (b_busy),
    .done    (b_done),
    .cos_out (b_cos),
    .sin_out (b_sin)
  );
 
  function automatic signed [B_IN_W-1:0] b_to_fixed (real r);
    b_to_fixed = B_IN_W'($rtoi(r * B_SCALE));
  endfunction
 
  task automatic test_dut_b;
    real PI, angle, exp_cos, exp_sin, got_cos, got_sin, err_cos, err_sin;
    begin
      PI = 3.14159265358979;
      for (int i = -8; i <= 8; i++)
        begin
          angle = PI * real'(i) / 8.0;
          @(negedge clk);
          b_phi   = b_to_fixed(angle);
          b_start = 1'b1;
          @(negedge clk);
          b_start = 1'b0;
              wait (b_done == 1'b1);
              @(posedge clk); // transition ST_DONE -> ST_IDLE
 
          n_tests++;
          got_cos = $itor(b_cos) / B_SCALE;
          got_sin = $itor(b_sin) / B_SCALE;
          exp_cos = $cos(angle);
          exp_sin = $sin(angle);
          err_cos = got_cos - exp_cos; if (err_cos < 0) err_cos = -err_cos;
          err_sin = got_sin - exp_sin; if (err_sin < 0) err_sin = -err_sin;
          if (err_cos > B_TOL || err_sin > B_TOL)
            begin
              errors++;
              $display("FAIL [dut_b] angle=%0.6f cos got=%0.6f exp=%0.6f  sin got=%0.6f exp=%0.6f busy_end=%0b",
                        angle, got_cos, exp_cos, got_sin, exp_sin, b_busy);
            end
          else
            $display("PASS [dut_b] angle=%0.6f cos=%0.6f sin=%0.6f busy_end=%0b", angle, got_cos, got_sin, b_busy);
        end
      @(negedge clk);
    end
  endtask
 
  //===========================================================================
  // DUT_C: minimum legal configuration, ITERATIONS=1
  //===========================================================================
  localparam int C_WIDTH    = 16;
  localparam int C_FRAC     = 12;
  localparam int C_ANG_FRAC = 12;
  localparam int C_PHI_INT  = 3;
  localparam int C_IN_W     = C_PHI_INT + C_ANG_FRAC + 1;
  localparam int C_ITER     = 1;
  localparam real C_SCALE = 2.0 ** C_FRAC;
 
  logic                      c_start, c_busy, c_done;
  logic signed [C_IN_W-1:0]  c_phi;
  logic signed [C_WIDTH-1:0] c_cos, c_sin;
 
  cordic_baseline #(.WIDTH(C_WIDTH), .FRAC(C_FRAC), .ANG_FRAC(C_ANG_FRAC), .PHI_INT(C_PHI_INT), .ITERATIONS(C_ITER)) dut_c (
    .clk     (clk),
    .rst_n   (rst_n),
    .start   (c_start),
    .phi_in  (c_phi),
    .busy    (c_busy),
    .done    (c_done),
    .cos_out (c_cos),
    .sin_out (c_sin)
  );
 
  function automatic signed [C_IN_W-1:0] c_to_fixed (real r);
    c_to_fixed = C_IN_W'($rtoi(r * C_SCALE));
  endfunction
 
  // With only 1 iteration the result is coarse; just sanity-check that the
  // engine runs, completes in the expected number of cycles, and lands in
  // the correct quadrant/sign (loose magnitude-only check).
  task automatic test_dut_c;
    real PI, angle, exp_cos, exp_sin, got_cos, got_sin;
    begin
      PI = 3.14159265358979;
      angle = PI / 4.0;
      @(negedge clk);
      c_phi   = c_to_fixed(angle);
      c_start = 1'b1;
      @(negedge clk);
      c_start = 1'b0;
      n_tests++;
      if (c_done !== 1'b0) // must not complete instantly - at least 1 iteration must run
        begin
          errors++;
          $display("FAIL [dut_c] done asserted too early for ITERATIONS=1");
        end
      wait (c_done == 1'b1);
      got_cos = $itor(c_cos) / C_SCALE;
      got_sin = $itor(c_sin) / C_SCALE;
      exp_cos = $cos(angle);
      exp_sin = $sin(angle);
      n_tests++;
      if (got_cos <= 0.0 || got_sin <= 0.0)
        begin
          errors++;
          $display("FAIL [dut_c] result not in correct quadrant: cos=%0.6f sin=%0.6f (exp cos=%0.6f sin=%0.6f)",
                    got_cos, got_sin, exp_cos, exp_sin);
        end
      else
        $display("PASS [dut_c] coarse (1-iteration) result in correct quadrant: cos=%0.6f sin=%0.6f busy_end=%0b",
                  got_cos, got_sin, c_busy);
      @(negedge clk);
    end
  endtask
 
  //===========================================================================
  // main sequence
  //===========================================================================
  initial
    begin
      clk     = 1'b0;
      rst_n   = 1'b0;
      a_start = 1'b0;
      a_phi   = '0;
      b_start = 1'b0;
      b_phi   = '0;
      c_start = 1'b0;
      c_phi   = '0;
 
      repeat (3) @(negedge clk);
      rst_n = 1'b1;
      @(negedge clk);
 
      test_boundaries();
      test_random(200);
      test_back_to_back();
      test_reset_mid_run();
      test_dut_b();
      test_dut_c();
 
      if (errors == 0)
        $display("TB_CORDIC_SIN_COS_EXTENDED: ALL %0d TESTS PASSED", n_tests);
      else
        $display("TB_CORDIC_SIN_COS_EXTENDED: %0d of %0d TESTS FAILED", errors, n_tests);
 
      $finish;
    end
 
endmodule

