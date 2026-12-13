`timescale 1ns/1ps
 
module tb_cordic_sin_cos
#(
  parameter int ITER    = 14,   // must match the DUT build (synthesis netlist generics)
  parameter int GUARD   = 2,
  parameter int PHI_INT = 2
);
 
  localparam int  WIDTH    = 16;
  localparam int  FRAC     = 14;
  localparam int  ANG_FRAC = 13;
  localparam int  IN_W     = PHI_INT + ANG_FRAC + 1;
  localparam int  EXP_LAT  = ITER + 5;
  localparam int  CLK_PERIOD = 10;                // ns (100 MHz)
  localparam int  DLY     = CLK_PERIOD / 2;
  localparam real PI      = 3.14159265358979323846;
  localparam real ASCALE  = 2.0 ** ANG_FRAC;
  localparam real OSCALE  = 2.0 ** FRAC;
  localparam real RANGE   = 2.0 ** PHI_INT;
  localparam real TOL     = 1.1 * 2.0 ** (1 - ITER) + (6.0 + 8.0 / (2.0 ** GUARD)) / OSCALE;
  localparam real TOL_ID  = 2.5 * TOL;
 
  localparam int  B_W = WIDTH, B_IN = IN_W;
  localparam real B_TOL   = 1.1 * 2.0 ** (-7) + 14.0 / OSCALE;
 
  logic                    clk = 1'b0;
  logic                    rst_n, start, busy, done;
  logic signed [IN_W-1:0]  phi_in;
  logic signed [WIDTH-1:0] cos_out, sin_out;
 
  logic                   b_start, b_busy, b_done;
  logic signed [B_IN-1:0] b_phi;
  logic signed [B_W-1:0]  b_cos, b_sin;
 
  logic                   c_start, c_busy, c_done;
  logic signed [B_IN-1:0] c_phi;
  logic signed [B_W-1:0]  c_cos, c_sin;
 
  // values captured at the last sampling edge
  logic                    s_busy, s_done, s_b_busy, s_b_done, s_c_busy, s_c_done;
  logic signed [WIDTH-1:0] s_cos, s_sin;
  logic signed [B_W-1:0]   s_b_cos, s_b_sin, s_c_cos, s_c_sin;
 
  int errors  = 0;
  int n_checks = 0;
  int t_err0;
 
  cordic_sin_cos #(
    .WIDTH(WIDTH), 
    .FRAC(FRAC), 
    .ANG_FRAC(ANG_FRAC), 
    .PHI_INT(PHI_INT),
    .ITERATIONS(ITER), 
    .GUARD(GUARD)
  ) dut (
    .clk(clk), 
    .rst_n(rst_n), 
    .start(start), 
    .phi_in(phi_in),
    .busy(busy), 
    .done(done), 
    .cos_out(cos_out), 
    .sin_out(sin_out)
  );
 
  cordic_sin_cos #(
    .WIDTH(B_W), 
    .FRAC(FRAC), 
    .ANG_FRAC(ANG_FRAC), 
    .PHI_INT(PHI_INT),
    .ITERATIONS(8), 
    .GUARD(0)
  ) dut_b (
    .clk(clk), 
    .rst_n(rst_n), 
    .start(b_start), 
    .phi_in(b_phi),
    .busy(b_busy), 
    .done(b_done), 
    .cos_out(b_cos), 
    .sin_out(b_sin)
  );
 
  cordic_sin_cos #(
    .WIDTH(B_W), 
    .FRAC(FRAC), 
    .ANG_FRAC(ANG_FRAC), 
    .PHI_INT(PHI_INT),
    .ITERATIONS(1), 
    .GUARD(0)
  ) dut_c (
    .clk(clk), 
    .rst_n(rst_n), 
    .start(c_start), 
    .phi_in(c_phi),
    .busy(c_busy), 
    .done(c_done), 
    .cos_out(c_cos), 
    .sin_out(c_sin)
  );
 
  always #(CLK_PERIOD/2) clk = ~clk;
 
  initial
  begin
    #20_000_000;
    $display("TB_CORDIC_SIN_COS: TIMEOUT");
    $finish;
  end
 
  // advance one clock cycle and land at the input drive point (posedge + DLY)
  task automatic tick;
    begin
      @(posedge clk);
      #(DLY);
    end
  endtask
 
  task automatic sample;
  begin
    @(posedge clk);
    s_busy   = busy;   s_done   = done;   s_cos   = cos_out; s_sin   = sin_out;
    s_b_busy = b_busy; s_b_done = b_done; s_b_cos = b_cos;   s_b_sin = b_sin;
    s_c_busy = c_busy; s_c_done = c_done; s_c_cos = c_cos;   s_c_sin = c_sin;
    #(DLY);
  end
  endtask
 
  function automatic real rabs (real x);
    return (x < 0.0) ? -x : x;
  endfunction
 
  function automatic logic signed [IN_W-1:0] to_code (real a);
    return IN_W'(longint'(a * ASCALE));
  endfunction
 
  localparam int GZF   = FRAC + GUARD;
  localparam int GSHL  = GZF - ANG_FRAC;
  localparam int K_MAX = int'(RANGE / (2.0 * PI)) + 1;
  longint atan_t [ITER];
  longint thr_t  [K_MAX];
  longint sub_t  [K_MAX];
  longint gain_g, quad_g;
  int     n_gold_bad = 0;
  int     n_gold     = 0;
 
  function automatic longint fixr (real r, int frac);
    real s;
    s = r * (2.0 ** real'(frac));
    return (s >= 0.0) ? longint'($floor(s + 0.5)) : -longint'($floor(-s + 0.5));
  endfunction
 
  function automatic void golden_init;
    real k;
    k = 1.0;
    for (int i = 0; i < ITER; i++)
    begin
      k = k * $sqrt(1.0 + 2.0 ** real'(-2 * i));
      atan_t[i] = fixr($atan(2.0 ** real'(-i)), GZF);
    end
    gain_g = fixr(1.0 / k, GZF);
    quad_g = fixr(PI / 2.0, GZF);
    for (int j = 1; j <= K_MAX; j++)
    begin
      thr_t[j-1] = fixr(real'(2*j - 1) * PI, GZF);
      sub_t[j-1] = fixr(real'(2*j) * PI, GZF);
    end
  endfunction
 
  // returns {cos, sin}
  function automatic logic [2*WIDTH-1:0] golden_calc (longint code);
    longint a, adj, t, x, y, z, xs, ys, rnd;
    logic [WIDTH-1:0] cv, sv;
    a   = code <<< GSHL;
    adj = 0;
    for (int j = 0; j < K_MAX; j++)
      begin
        if (a > thr_t[j])       adj = sub_t[j];
        else if (a < -thr_t[j]) adj = -sub_t[j];
      end
    t = a - adj;
    if (t > quad_g)       begin x = 0;      y = gain_g;  z = t - quad_g; end
    else if (t < -quad_g) begin x = 0;      y = -gain_g; z = t + quad_g; end
    else                  begin x = gain_g; y = 0;       z = t; end
    for (int i = 0; i < ITER; i++)
      begin
        xs = x >>> i;
        ys = y >>> i;
        if (z >= 0) begin x = x - ys; y = y + xs; z = z - atan_t[i]; end
        else        begin x = x + ys; y = y - xs; z = z + atan_t[i]; end
      end
    rnd = (64'd1 << GUARD) >> 1;
    x = (x + rnd) >>> GUARD;
    y = (y + rnd) >>> GUARD;
    cv = x[WIDTH-1:0];
    sv = y[WIDTH-1:0];
    return {cv, sv};
  endfunction
 
  task automatic begin_test (string name);
    t_err0 = errors;
    $display("--- %s", name);
  endtask
 
  task automatic end_test (string name);
    $display("%s : %s (%0d errors)", name, (errors == t_err0) ? "PASS" : "FAIL", errors - t_err0);
  endtask
 
  // compares the captured outputs (s_cos/s_sin) with the ideal sin/cos
  task automatic check (string tag, real ang);
    real gc, gs, ec, es;
    logic [2*WIDTH-1:0] g;
    begin
      gc = $itor(s_cos) / OSCALE;
      gs = $itor(s_sin) / OSCALE;
      ec = $cos(ang);
      es = $sin(ang);
      n_checks++;
      n_gold++;
      g = golden_calc(longint'(ang * ASCALE));
      if ({s_cos, s_sin} !== g)
      begin
        errors++;
        n_gold_bad++;
        $display("[%t] FAIL [%s] golden mismatch ang=%0.6f code=%0d: cos got=%h gold=%h | sin got=%h gold=%h", $realtime, tag, ang, longint'(ang * ASCALE), s_cos, g[2*WIDTH-1:WIDTH], s_sin, g[WIDTH-1:0]);
      end
      else
      begin
        $display("[%t] PASS [%s] golden match ang=%0.6f code=%0d: cos got=%h gold=%h | sin got=%h gold=%h", $realtime, tag, ang, longint'(ang * ASCALE), s_cos, g[2*WIDTH-1:WIDTH], s_sin, g[WIDTH-1:0]);
      end
      if (rabs(gc - ec) > TOL || rabs(gs - es) > TOL || rabs(gc*gc + gs*gs - 1.0) > TOL_ID)
      begin
        errors++;
        $display("[%t] FAIL [%s] ang=%0.6f cos got=%0.6f exp=%0.6f sin got=%0.6f exp=%0.6f", $realtime, tag, ang, gc, ec, gs, es);
      end
      else
      begin
        $display("[%t] PASS [%s] ang=%0.6f cos got=%0.6f exp=%0.6f sin got=%0.6f exp=%0.6f", $realtime, tag, ang, gc, ec, gs, es);
      end
    end
  endtask
 
  // DUT must be idle on entry (true at the end of any previous run_code).
  // Returns once the sample where done==1 has been captured.
  task automatic run_code (logic signed [IN_W-1:0] c, output real ang);
  begin
    ang = $itor(c) / ASCALE;
    phi_in = c;
    start  = 1'b1;
    tick();
    start  = 1'b0;
    sample();
    while (!s_done) sample();
  end
  endtask
 
  // angles outside the representable input range (+-RANGE rad) are skipped
  task automatic do_ang (string tag, real a);
    real u;
    if (rabs(a) < RANGE - 2.0 / ASCALE)
      begin
        run_code(to_code(a), u);
        check(tag, u);
      end
  endtask
 
  task automatic s1_ramp;
    begin_test("S1 in-range ramp");
    for (int i = 0; i <= 32; i++)
      do_ang("S1", -PI + 2.0*PI*real'(i)/32.0);
    end_test("S1");
  endtask
 
  task automatic s2_boundaries;
    real v [14] = '{0.0, PI/4.0, -PI/4.0, PI/2.0, -PI/2.0, 3.0*PI/4.0, -3.0*PI/4.0, PI, -PI,
                    PI/2.0 + 8.0/ASCALE, PI/2.0 - 8.0/ASCALE, -PI/2.0 + 8.0/ASCALE, -PI/2.0 - 8.0/ASCALE, 1.0/ASCALE};
    begin_test("S2 quadrant boundaries");
    for (int i = 0; i < 14; i++)
      do_ang("S2", v[i]);
    end_test("S2");
  endtask
 
  task automatic s3_oor_pos;
    real m [10] = '{3.15, 3.2, 3.3, 3.5, 3.7, 3.9, 3.99, PI + 1.0/ASCALE, PI + 8.0/ASCALE, 3.8};
    begin_test("S3 out-of-range positive (auto-normalize)");
    for (int i = 0; i < 10; i++)
      do_ang("S3", m[i]);
    end_test("S3");
  endtask
 
  task automatic s4_oor_neg;
    real m [10] = '{3.15, 3.2, 3.3, 3.5, 3.7, 3.9, 3.99, PI + 1.0/ASCALE, PI + 8.0/ASCALE, 3.8};
    begin_test("S4 out-of-range negative (auto-normalize)");
    for (int i = 0; i < 10; i++)
      do_ang("S4", -m[i]);
    end_test("S4");
  endtask
 
  task automatic s5_thresholds_extremes;
    real u;
    begin_test("S5 wrap thresholds + extreme codes");
    for (int k = 1; k <= 9; k++)
      for (int d = -2; d <= 2; d++)
        begin
          do_ang("S5+", real'(2*k-1)*PI + real'(d)/ASCALE);
          do_ang("S5-", -(real'(2*k-1)*PI + real'(d)/ASCALE));
        end
    run_code({1'b0, {(IN_W-1){1'b1}}}, u);           check("S5 max code", u);
    run_code($signed({1'b1, {(IN_W-1){1'b0}}}), u);  check("S5 min code", u);
    end_test("S5");
  endtask
 
  task automatic s6_protocol;
    int lat;
    real ang;
    logic signed [WIDTH-1:0] cc, ss;
    begin_test("S6 protocol / latency");
    ang = 1.0;
    tick();
    phi_in = to_code(ang);
    start  = 1'b1;
    tick();
    start  = 1'b0;
    lat = 1;
    sample();
    while (!s_done)
      begin
        if (s_busy !== 1'b1) begin errors++; $display("FAIL [S6] busy low while running (lat=%0d)", lat); end
        sample();
        lat++;
      end
    if (lat != EXP_LAT) begin errors++; $display("FAIL [S6] latency %0d != expected %0d", lat, EXP_LAT); end
    if (s_busy !== 1'b1) begin errors++; $display("FAIL [S6] busy low in done cycle"); end
    check("S6", $itor(to_code(ang)) / ASCALE);
    cc = s_cos;
    ss = s_sin;
    sample();
    if (s_busy !== 1'b0 || s_done !== 1'b0) begin errors++; $display("FAIL [S6] busy/done not cleared after done"); end
    repeat (3)
      begin
        sample();
        if (s_cos !== cc || s_sin !== ss) begin errors++; $display("FAIL [S6] outputs not held while idle"); end
      end
    end_test("S6");
  endtask
 
  task automatic s7_start_ignored;
    real a, b, u;
    begin_test("S7 start ignored while busy");
    a = 0.7;
    b = -2.9;
    u = $itor(to_code(a)) / ASCALE;
    tick();
    phi_in = to_code(a);
    start  = 1'b1;
    tick();
    start  = 1'b0;
    repeat (4) tick();
    phi_in = to_code(b);
    start  = 1'b1;
    tick();
    start  = 1'b0;
    sample();
    while (!s_done) sample();
    check("S7 first request wins", u);
    repeat (3) sample();
    if (s_busy !== 1'b0) begin errors++; $display("FAIL [S7] spurious second run started"); end
    end_test("S7");
  endtask
 
  task automatic s8_b2b_reset;
    real v [8] = '{0.5, 3.5, -3.9, 3.0, -2.5, 3.99, PI/2.0 + 0.01, -PI/2.0 - 0.01};
    begin_test("S8 back-to-back starts + reset recovery");
    for (int i = 0; i < 8; i++)
      do_ang("S8 b2b", v[i]);
    tick();
    phi_in = to_code(1.2);
    start  = 1'b1;
    tick();
    start  = 1'b0;
    repeat (4) tick();
    rst_n = 1'b0;
    tick();
    sample();
    if (s_busy !== 1'b0 || s_done !== 1'b0) begin errors++; $display("FAIL [S8] reset did not return FSM to idle"); end
    rst_n = 1'b1;
    tick();
    do_ang("S8 post-reset", -2.7);
    end_test("S8");
  endtask
 
  task automatic s9_random;
    real u;
    begin_test("S9 random full-range codes");
    for (int i = 0; i < 300; i++)
      begin
        run_code($signed(IN_W'($urandom())), u);
        check("S9", u);
      end
    end_test("S9");
  endtask
 
  task automatic s10_alt_cfg;
    real a, u, gc, gs;
    begin_test("S10 alternate configs (ITER=8 GUARD=0, ITER=1 GUARD=0)");
    for (int i = -8; i <= 8; i++)
      begin
        a = PI*real'(i)/8.0;
        u = $itor(longint'(a * ASCALE)) / ASCALE;
        tick();
        b_phi   = B_IN'(longint'(a * ASCALE));
        b_start = 1'b1;
        tick();
        b_start = 1'b0;
        sample();
        if (s_b_busy !== 1'b1) begin errors++; $display("FAIL [S10 ITER=8] busy low right after start"); end
        while (!s_b_done) sample();
        gc = $itor(s_b_cos) / OSCALE;
        gs = $itor(s_b_sin) / OSCALE;
        n_checks++;
        if (rabs(gc - $cos(u)) > B_TOL || rabs(gs - $sin(u)) > B_TOL)
          begin
            errors++;
            $display("FAIL [S10 ITER=8] ang=%0.6f cos got=%0.6f exp=%0.6f sin got=%0.6f exp=%0.6f", u, gc, $cos(u), gs, $sin(u));
          end
      end
    tick();
    c_phi   = B_IN'(longint'((PI/4.0) * ASCALE));
    c_start = 1'b1;
    tick();
    c_start = 1'b0;
    sample();
    if (s_c_done !== 1'b0 || s_c_busy !== 1'b1) begin errors++; $display("FAIL [S10 ITER=1] unexpected busy/done right after start"); end
    while (!s_c_done) sample();
    gc = $itor(s_c_cos) / OSCALE;
    gs = $itor(s_c_sin) / OSCALE;
    n_checks++;
    if (rabs(gc - $cos(PI/4.0)) > 0.05 || rabs(gs - $sin(PI/4.0)) > 0.05)
      begin
        errors++;
        $display("FAIL [S10 ITER=1] pi/4 cos=%0.6f sin=%0.6f", gc, gs);
      end
    end_test("S10");
  endtask
 
  initial
  begin
    rst_n   = 1'b0;
    start   = 1'b0;
    b_start = 1'b0;
    c_start = 1'b0;
    phi_in  = '0;
    b_phi   = '0;
    c_phi   = '0;
    golden_init();
    repeat (3) tick();
    rst_n = 1'b1;
    tick();

    s1_ramp();
    s2_boundaries();
    s3_oor_pos();
    s4_oor_neg();
    s5_thresholds_extremes();
    s6_protocol();
    s7_start_ignored();
    s8_b2b_reset();
    s9_random();
    s10_alt_cfg();

    $display("GOLDEN SUMMARY: %0d of %0d samples differ from the bit-accurate golden model", n_gold_bad, n_gold);
    if (errors == 0)
      $display("TB_CORDIC_SIN_COS: ALL TESTS PASSED (%0d checks)", n_checks);
    else
      $display("TB_CORDIC_SIN_COS: FAILED (%0d errors / %0d checks)", errors, n_checks);
    $finish;
  end
 
endmodule

