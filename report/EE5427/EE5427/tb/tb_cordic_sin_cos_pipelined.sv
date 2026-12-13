`timescale 1ns/1ps
 
module tb_cordic_sin_cos_pipelined
#(
  // These must match the DUT build (synthesis netlist generics).
  parameter int PHI_INT    = 2,
  parameter int FRAC       = 14,   // fractional bits of cos/sin: Q(16-FRAC).FRAC
  parameter int ITER       = 14,   // rotations, 1..16
  parameter int PIPE_STEP  = 1,    // rotations per pipeline stage, 1..ITER
  parameter int GUARD      = 2,    // extra internal LSBs
  parameter int CLK_PERIOD = 10    // ns (10 = 100 MHz, 8 = 125 MHz)
);
 
  localparam int  WIDTH    = 16;
  localparam int  IN_W     = WIDTH;
  localparam int  ANG_FRAC = IN_W - 1 - PHI_INT;
 
  if (PHI_INT < 1 || PHI_INT > 4)
    $fatal(1, "TB config: PHI_INT=%0d out of 1..4 (phi_in range +-2^PHI_INT rad)", PHI_INT);
  if (FRAC < 4 || FRAC > WIDTH - 2)
    $fatal(1, "TB config: FRAC=%0d out of 4..%0d (cos/sin need a sign bit and the integer bit for +-1)", FRAC, WIDTH - 2);
  if (ITER < 1 || ITER > 16)
    $fatal(1, "TB config: ITER=%0d out of 1..16", ITER);
  if (PIPE_STEP < 1 || PIPE_STEP > ITER)
    $fatal(1, "TB config: PIPE_STEP=%0d out of 1..ITER", PIPE_STEP);
  if (GUARD < 0 || GUARD > 6)
    $fatal(1, "TB config: GUARD=%0d out of 0..6", GUARD);
  if (FRAC + GUARD < ANG_FRAC)
    $fatal(1, "TB config: FRAC+GUARD=%0d < ANG_FRAC=%0d (the angle path would lose input bits)", FRAC + GUARD, ANG_FRAC);
 
  localparam int  LATENCY  = ((ITER + PIPE_STEP - 1) / PIPE_STEP) + 5;
  int             DLY     = CLK_PERIOD / 2;
  localparam real PI      = 3.14159265358979323846;
  localparam real ASCALE  = 2.0 ** ANG_FRAC;
  localparam real OSCALE  = 2.0 ** FRAC;
  localparam real RANGE   = 2.0 ** PHI_INT;
  localparam real TOL     = 1.1 * 2.0 ** (1 - ITER) + (6.0 + 8.0 / (2.0 ** GUARD)) / OSCALE;
  localparam real TOL_ID  = 2.5 * TOL;
 
  logic                    clk = 1'b0;
  logic                    rst_n, valid_in, valid_out;
  logic signed [IN_W-1:0]  phi_in;
  logic signed [WIDTH-1:0] cos_out, sin_out;
 
  cordic_sin_cos_pipelined #(.WIDTH(WIDTH), .FRAC(FRAC), .ANG_FRAC(ANG_FRAC), .PHI_INT(PHI_INT),
                             .ITERATIONS(ITER), .PIPE_STEP(PIPE_STEP), .GUARD(GUARD)) dut (
    .clk(clk), .rst_n(rst_n), .valid_in(valid_in), .phi_in(phi_in),
    .valid_out(valid_out), .cos_out(cos_out), .sin_out(sin_out)
  );
 
  always #(CLK_PERIOD/2) clk = ~clk;
 
  initial
  begin
    #50_000_000;
    $display("TB_CORDIC_SIN_COS_PIPELINED: TIMEOUT");
    $finish;
  end
 
  real exp_q [$];
  int  errors   = 0;
  int  n_checks = 0;
  int  n_sent   = 0;
  int  n_recv   = 0;
  int  t_err0;
  bit  quiet    = 1'b0;
 
  // plusargs:  +VERBOSE          print SEND / CHECK line for every sample
  localparam int GZF   = FRAC + GUARD;
  localparam int GXW   = WIDTH + GUARD;
  localparam int GZW   = GZF + 4;
  localparam int GSHL  = GZF - ANG_FRAC;
  localparam int K_MAX = int'(RANGE / (2.0 * PI)) + 1;
  longint atan_t [ITER];
  longint thr_t  [K_MAX];
  longint sub_t  [K_MAX];
  longint gain_g, quad_g;
  longint code_q  [$];
  real    tsent_q [$];
  bit     verbose = 1'b1;
  int     trace_max = 3;
  int     n_trace   = 0;
  int     n_gold_bad = 0;
  int     n_tol_only = 0;
  int     hist_c [WIDTH];
  int     hist_s [WIDTH];
  string  cur_test = "";
 
  localparam int DBG_N = 80;
  int  dbg_cnt = 0;
  real t_edge = 0.0;
  real od_max = 0.0;
  real od_min = 1.0e9;
  always @(posedge clk) t_edge = $realtime;
  always @(cos_out, sin_out, valid_out)
    if (rst_n === 1'b1 && $realtime > 300.0)
    begin
      real d;
      d = $realtime - t_edge;
      if (DBG_N > 0 && dbg_cnt < DBG_N)
        begin
          dbg_cnt++;
          $display("DBG t=%0.3f ns (+%0.3f after TB edge): valid_out=%b cos_out=%h sin_out=%h", $realtime, d, valid_out, cos_out, sin_out);
        end
      if (d > od_max) od_max = d;
      if (d < od_min) od_min = d;
    end
 
  function automatic real rabs (real x);
    return (x < 0.0) ? -x : x;
  endfunction
 
  function automatic logic signed [IN_W-1:0] to_code (real a);
    return IN_W'(longint'(a * ASCALE));
  endfunction
 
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
 
  function automatic logic [2*WIDTH-1:0] golden_calc (longint code, bit prt);
    longint a, adj, t, x, y, z, xs, ys, rnd;
    logic [GXW-1:0] xv, yv;
    logic [GZW-1:0] zv;
    logic [WIDTH-1:0] cv, sv;
    a   = code <<< GSHL;
    adj = 0;
    for (int j = 0; j < K_MAX; j++)
      begin
        if (a > thr_t[j])       adj = sub_t[j];
        else if (a < -thr_t[j]) adj = -sub_t[j];
      end
    t = a - adj;
    if (prt)
      begin
        zv = t[GZW-1:0];
        $display("DBG-GOLD   code=%0d (0x%h) ang=%0.6f phi_s=%0d wrap_adj=%0d thr0=%0d", code, IN_W'(code), real'(code) / ASCALE, a, adj, thr_t[0]);
        $display("DBG-GOLD   t_q      z=%h (%0d = %0.6f rad)", zv, t, real'(t) / (2.0 ** GZF));
      end
    if (t > quad_g)       begin x = 0;      y = gain_g;  z = t - quad_g; end
    else if (t < -quad_g) begin x = 0;      y = -gain_g; z = t + quad_g; end
    else                  begin x = gain_g; y = 0;       z = t; end
    if (prt)
      begin
        xv = x[GXW-1:0]; yv = y[GXW-1:0]; zv = z[GZW-1:0];
        $display("DBG-GOLD   quad     x=%h y=%h z=%h   (%0d %0d %0d)", xv, yv, zv, x, y, z);
      end
    for (int i = 0; i < ITER; i++)
      begin
        xs = x >>> i;
        ys = y >>> i;
        if (z >= 0) begin x = x - ys; y = y + xs; z = z - atan_t[i]; end
        else        begin x = x + ys; y = y - xs; z = z + atan_t[i]; end
        if (prt)
          begin
            xv = x[GXW-1:0]; yv = y[GXW-1:0]; zv = z[GZW-1:0];
            $display("DBG-GOLD   rot[%2d]  x=%h y=%h z=%h   (%0d %0d %0d)", i, xv, yv, zv, x, y, z);
          end
      end
    rnd = (64'd1 << GUARD) >> 1;
    x = (x + rnd) >>> GUARD;
    y = (y + rnd) >>> GUARD;
    cv = x[WIDTH-1:0];
    sv = y[WIDTH-1:0];
    if (prt)
      $display("DBG-GOLD   out      cos=%h (%0.6f) sin=%h (%0.6f)", cv, real'($signed(cv)) / OSCALE, sv, real'($signed(sv)) / OSCALE);
    return {cv, sv};
  endfunction
 
  task automatic dbg_compare (longint code, real ts, bit tol_fail);
    logic [2*WIDTH-1:0] g;
    logic [WIDTH-1:0] gcs, gsn, xc, xsn, ucos, usin;
    bit gm;
    g    = golden_calc(code, 1'b0);
    gcs  = g[2*WIDTH-1:WIDTH];
    gsn  = g[WIDTH-1:0];
    ucos = WIDTH'(cos_out);
    usin = WIDTH'(sin_out);
    xc   = ucos ^ gcs;
    xsn  = usin ^ gsn;
    gm   = (^xc === 1'bx) || (^xsn === 1'bx) || (xc != '0) || (xsn != '0);
    if (gm)
      begin
        n_gold_bad++;
        errors++;
        for (int k = 0; k < WIDTH; k++)
        begin
          if (xc[k]  !== 1'b0) hist_c[k]++;
          if (xsn[k] !== 1'b0) hist_s[k]++;
        end
        $display("[%t] DBG-GOLD GOLDEN-MISMATCH #%0d [%s] chk=%0d code=%0d (0x%h) ang=%0.6f sent@%0.3fns checked@%0.3fns tol_fail=%0b",
                 $realtime, n_gold_bad, cur_test, n_checks, code, IN_W'(code), real'(code) / ASCALE, ts, $realtime, tol_fail);
        $display("[%t] DBG-GOLD   cos got=%h gold=%h xor=%h | sin got=%h gold=%h xor=%h | err_lsb cos=%0d sin=%0d",
                 $realtime, ucos, gcs, xc, usin, gsn, xsn, int'($signed(ucos)) - int'($signed(gcs)), int'($signed(usin)) - int'($signed(gsn)));
        if (n_trace < trace_max)
          begin
            n_trace++;
            void'(golden_calc(code, 1'b1));
          end
      end
    else if (tol_fail)
      begin
        n_tol_only++;
        $display("[%t] DBG-GOLD TOL-ONLY chk=%0d code=%0d: DUT equals golden model but exceeds TB tolerance (algorithm/model issue, not netlist)", $realtime, n_checks, code);
      end
    else if (verbose)
      $display("[%t] DBG-GOLD CHECK-OK chk=%0d code=%0d cos=%h sin=%h", $realtime, n_checks, code, ucos, usin);
  endtask
 
  task automatic tick;
    begin
      @(posedge clk);
      #(DLY);
    end
  endtask
 
  // (valid_in is stable around the posedge, so sampling here is race-free)
  logic [LATENCY-1:0] vpipe;
  always @(posedge clk)
    if (!rst_n) vpipe <= '0;
    else        vpipe <= {vpipe[LATENCY-2:0], valid_in};
 
  always @(posedge clk)
    if (rst_n)
    begin
      real gc, gs, ang, ts;
      longint code;
      bit tol_fail;
      if (valid_out !== vpipe[LATENCY-1])
      begin
        errors++;
        $display("FAIL valid_out (%b) != valid_in delayed by %0d (%b) @%0t", valid_out, LATENCY, vpipe[LATENCY-1], $time);
      end
      if (valid_out === 1'b1)
      begin
        n_recv++;
        if (quiet)
        begin
          errors++;
          $display("FAIL valid_out asserted while pipeline must be flushed @%0t", $time);
        end
        else if (exp_q.size() == 0)
        begin
          errors++;
          $display("FAIL unexpected valid_out with empty expected queue @%0t", $time);
        end
        else
        begin
          ang  = exp_q.pop_front();
          code = code_q.pop_front();
          ts   = tsent_q.pop_front();
          gc   = $itor(cos_out) / OSCALE;
          gs   = $itor(sin_out) / OSCALE;
          n_checks++;
          tol_fail = (rabs(gc - $cos(ang)) > TOL || rabs(gs - $sin(ang)) > TOL || rabs(gc*gc + gs*gs - 1.0) > TOL_ID);
          if (tol_fail)
          begin
            errors++;
            $display("[%t] FAIL ang=%0.6f cos got=%0.6f exp=%0.6f sin got=%0.6f exp=%0.6f", $realtime, ang, gc, $cos(ang), gs, $sin(ang));
          end
          else
          begin
            $display("[%t] PASS ang=%0.6f cos got=%0.6f exp=%0.6f sin got=%0.6f exp=%0.6f", $realtime, ang, gc, $cos(ang), gs, $sin(ang));
          end
          dbg_compare(code, ts, tol_fail);
        end
      end
    end
 
  task automatic send_code (logic signed [IN_W-1:0] c);
  begin
    valid_in = 1'b1;
    phi_in   = c;
    exp_q.push_back($itor(c) / ASCALE);
    code_q.push_back(longint'(c));
    tsent_q.push_back($realtime);
    if (verbose)
      $display("DBG-GOLD SEND idx=%0d t=%0.3fns phi_in=%0d (0x%h) ang=%0.6f", n_sent, $realtime, c, c, $itor(c) / ASCALE);
    n_sent++;
    tick();
  end
  endtask
 
  // angles outside the representable input range (+-RANGE rad) are skipped
  task automatic send_ang (real a);
    if (rabs(a) < RANGE - 2.0 / ASCALE)
      send_code(to_code(a));
  endtask
 
  task automatic idle (int n);
  begin
    valid_in = 1'b0;
    repeat (n) tick();
  end
  endtask
 
  task automatic drain;
    idle(LATENCY + 3);
  endtask
 
  task automatic begin_test (string name);
  begin
    drain();
    t_err0 = errors;
    cur_test = name;
    $display("--- %s  (t=%0.3f ns, n_sent=%0d)", name, $realtime, n_sent);
  end
  endtask
 
  task automatic end_test (string name);
  begin
    drain();
    if (exp_q.size() != 0)
      begin
        errors++;
        $display("FAIL [%s] %0d expected outputs never appeared", name, exp_q.size());
        exp_q.delete();
        code_q.delete();
        tsent_q.delete();
      end
    $display("%s : %s (%0d errors)", name, (errors == t_err0) ? "PASS" : "FAIL", errors - t_err0);
  end
  endtask
 
  task automatic p1_ramp;
    begin_test("P1 full-throughput ramp");
    for (int i = 0; i < 400; i++)
      send_ang(-PI + 2.0*PI*real'(i)/399.0);
    end_test("P1");
  endtask
 
  task automatic p2_oor_ramp;
    begin_test("P2 auto-normalization ramp -RANGE..RANGE");
    for (int i = 0; i < 400; i++)
      send_ang(-RANGE + 2.0*RANGE*real'(i)/399.0);
    end_test("P2");
  endtask
 
  task automatic p3_multiples;
    begin_test("P3 multiples of PI/2 up to +-20PI");
    for (int k = -40; k <= 40; k++)
      send_ang(real'(k) * PI / 2.0);
    end_test("P3");
  endtask
 
  task automatic p4_thresholds;
    begin_test("P4 wrap thresholds +-2 LSB");
    for (int k = 1; k <= 9; k++)
      for (int d = -2; d <= 2; d++)
        begin
          send_ang(real'(2*k-1)*PI + real'(d)/ASCALE);
          send_ang(-(real'(2*k-1)*PI + real'(d)/ASCALE));
        end
    end_test("P4");
  endtask
 
  task automatic p5_extremes;
    begin_test("P5 extreme codes");
    send_code({1'b0, {(IN_W-1){1'b1}}});
    send_code($signed({1'b1, {(IN_W-1){1'b0}}}));
    send_code('0);
    send_code(IN_W'(1));
    send_code(-IN_W'(1));
    send_code({1'b0, {(IN_W-2){1'b1}}, 1'b0});
    send_code($signed({1'b1, {(IN_W-2){1'b0}}, 1'b1}));
    end_test("P5");
  endtask
 
  task automatic p6_random_gaps;
    begin_test("P6 random angles with random valid gaps");
    for (int i = 0; i < 300; i++)
      begin
        send_code($signed(IN_W'($urandom())));
        idle(int'($urandom_range(0, 2)));
      end
    end_test("P6");
  endtask
 
  task automatic p7_isolated;
    real v [8] = '{0.25, -0.25, PI/2.0, 5.0*PI, -8.0*PI, 3.0, -3.0, 20.0*PI};
    begin_test("P7 isolated samples, empty pipeline between");
    for (int i = 0; i < 8; i++)
      begin
        send_ang(v[i]);
        idle(LATENCY + 4);
      end
    end_test("P7");
  endtask
 
  task automatic p8_reset_flush;
    begin_test("P8 reset flush mid-stream + recovery");
    for (int i = 0; i < 25; i++)
      send_ang(0.1 * real'(i));
    valid_in = 1'b0;
    rst_n    = 1'b0;
    exp_q.delete();
    code_q.delete();
    tsent_q.delete();
    repeat (3) tick();
    rst_n = 1'b1;
    quiet = 1'b1;
    repeat (LATENCY + 3) tick();
    quiet = 1'b0;
    for (int i = 0; i < 5; i++)
      send_ang(-1.0 - 0.7 * real'(i));
    end_test("P8");
  endtask
 
  task automatic p9_tiny;
    begin_test("P9 tiny angles");
    for (int i = -64; i <= 64; i++)
      send_code(IN_W'(i));
    end_test("P9");
  endtask
 
  task automatic p10_dense_random;
    begin_test("P10 dense random stream");
    for (int i = 0; i < 1000; i++)
      send_code($signed(IN_W'($urandom())));
    end_test("P10");
  endtask
 
  initial
  begin
    longint tcode;
    bit pa_ok;
    golden_init();
    if ($test$plusargs("VERBOSE")) verbose = 1'b1;
    pa_ok = $value$plusargs("DLY=%d", DLY);
    $display("DBG-GOLD input drive point DLY=%0d ns after the TB rising edge (CLK_PERIOD %0d ns)", DLY, CLK_PERIOD);
    pa_ok = $value$plusargs("TRACE_MAX=%d", trace_max);
    if ($value$plusargs("TRACE_CODE=%d", tcode))
      begin
        $display("DBG-GOLD stage table for requested code %0d:", tcode);
        void'(golden_calc(tcode, 1'b1));
      end
    $display("DBG-GOLD golden consts: GZF=%0d GXW=%0d GZW=%0d GSHL=%0d gain=%0d (0x%h) quad=%0d thr0=%0d sub0=%0d LATENCY=%0d TOL=%0.6f (%0.1f LSB)",
              GZF, GXW, GZW, GSHL, gain_g, gain_g[GXW-1:0], quad_g, thr_t[0], sub_t[0], LATENCY, TOL, TOL * OSCALE);
    rst_n    = 1'b0;
    valid_in = 1'b0;
    phi_in   = '0;
    repeat (3) tick();
    rst_n = 1'b1;
    tick();

    p1_ramp();
    p2_oor_ramp();
    p3_multiples();
    p4_thresholds();
    p5_extremes();
    p6_random_gaps();
    p7_isolated();
    p8_reset_flush();
    p9_tiny();
    p10_dense_random();
    drain();

    $display("INFO: observed clock-to-output delay: min %0.3f ns, max %0.3f ns (CLK_PERIOD %0d ns; outputs are sampled at the next rising edge, valid only if max < CLK_PERIOD)",
              od_min, od_max, CLK_PERIOD);

    $display("DBG-GOLD SUMMARY: %0d of %0d samples differ from the bit-accurate golden model; %0d exceed TB tolerance while equal to golden (model issue)",
              n_gold_bad, n_checks, n_tol_only);
    $display("DBG-GOLD flipped-bit histogram (bit 15 .. 0), number of samples with that output bit wrong:");
    $write("DBG-GOLD   cos:");
    for (int k = WIDTH - 1; k >= 0; k--) $write(" %0d", hist_c[k]);
    $write("\n");
    $write("DBG-GOLD   sin:");
    for (int k = WIDTH - 1; k >= 0; k--) $write(" %0d", hist_s[k]);
    $write("\n");
    if (errors == 0)
      $display("TB_CORDIC_SIN_COS_PIPELINED: ALL TESTS PASSED (%0d checks, %0d sent, %0d received)", n_checks, n_sent, n_recv);
    else
      $display("TB_CORDIC_SIN_COS_PIPELINED: FAILED (%0d errors / %0d checks)", errors, n_checks);
    $finish;
  end
 
endmodule

