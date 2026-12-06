//-----------------------------------------------------------------------------
// tb_cordic_top_nexys7_demo : (16-bit Q3.13 / Q2.14) Pure-UART Demo TB
//
// Pure pin-level verification & waveform demo for cordic_top_nexys7 at 100 MHz
// (3-byte RX / 4-byte TX, zero DDS IP). Defaults CLKS_PER_BIT=864
// for Vivado IP netlists (100 MHz / 115200 bps); override with -GCLKS_PER_BIT=16
// in Verilator fast behavioral simulation.
//
// 4-Stage Pure UART Demo Sequence:
//   Stage 1 : 1_RESET           - 40-cycle reset hold, LEDs=0
//   Stage 2 : 2_MANUAL_ANGLES   - CmdCalc UART angles: 0.0, PI/4, PI/2, -PI/3, PI, 1.15*PI
//   Stage 3 : 3_AUTO_HOST_SWEEP - Host-driven continuous sweep across [-3.95, +3.95] rad
//   Stage 4 : 4_NOP_AND_RECOVERY- CmdNop (0x00) + invalid 0x02 -> 0 leaked -> CmdCalc recovery
//-----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_cordic_top_nexys7_demo #(
  parameter int CLKS_PER_BIT = 864
);

  localparam int  WIDTH      = 16;
  localparam int  FRAC       = 14;
  localparam int  ANG_FRAC   = 13;
  localparam int  PHI_INT    = 2;
  localparam int  ITER       = 14;
  localparam int  GUARD      = 2;
  localparam int  IN_W       = PHI_INT + ANG_FRAC + 1; // 16-bit Q3.13
  localparam real CLK_PERIOD = 10.0;              // 100 MHz clock
  localparam real DLY        = CLK_PERIOD / 2.0;  // 5.0 ns
  localparam real PI         = 3.14159265358979323846;
  localparam real ASCALE     = 2.0 ** ANG_FRAC;
  localparam real OSCALE     = 2.0 ** FRAC;
  localparam real TOL        = 1.1 * (2.0 ** (1 - ITER)) + (6.0 + 8.0 / (2.0 ** GUARD)) / OSCALE;
  localparam real TOL_ID     = 2.5 * TOL;

  localparam logic [7:0] CMD_NOP     = 8'h00;
  localparam logic [7:0] CMD_CALC    = 8'h01;
  localparam int         N_DEMO_SWEEP = 13;

  // Pin-level DUT interface signals
  logic       clk_i     = 1'b0;
  logic       rst_ni    = 1'b0;
  logic       uart_rx_i = 1'b1;
  logic       uart_tx_o;
  logic [2:0] led_o;

  // Waveform-friendly demo visibility signals
  logic [2:0]         demo_stage_id      = 3'd0;
  logic [143:0]       demo_stage_name    = "0_INIT            ";
  logic [7:0]         host_cmd_opcode    = 8'h00;
  real                host_req_angle_rad = 0.0;
  real                host_req_angle_deg = 0.0;
  logic               pkt_rx_strobe      = 1'b0;
  logic signed [15:0] rx_cos_q2_14       = 16'sd0;
  logic signed [15:0] rx_sin_q2_14       = 16'sd0;
  real                rx_cos_real        = 0.0;
  real                rx_sin_real        = 0.0;
  real                rx_mag_sq          = 0.0;

  // Pure pin-level DUT instantiation (default parameters match wrapper)
  cordic_top_nexys7 dut (
    .clk_i     (clk_i),
    .rst_ni    (rst_ni),
    .uart_rx_i (uart_rx_i),
    .uart_tx_o (uart_tx_o),
    .led_o     (led_o)
  );

  always #(CLK_PERIOD / 2.0) clk_i = ~clk_i;

`ifdef DUMP_VCD
  initial begin
    $dumpfile("wave_top_wrap.vcd");
    $dumpvars(0, tb_cordic_top_nexys7_demo);
  end
`endif

  // Global simulation timeout watchdog (800 ms)
  initial begin
    #800_000_000;
    $display("TB_CORDIC_TOP_NEXYS7_DEMO: TIMEOUT @%0t", $time);
    $finish;
  end

  int  errors     = 0;
  int  n_checks   = 0;
  int  n_cmd_sent = 0;
  int  n_pkt_recv = 0;
  int  t_err0     = 0;
  byte tx_mon_q [$];

  function automatic real rabs(real x);
    return (x < 0.0) ? -x : x;
  endfunction

  function automatic logic signed [IN_W-1:0] to_code(real a);
    return IN_W'(longint'(a * ASCALE));
  endfunction

  task automatic tick(int n = 1);
    repeat (n) begin
      @(posedge clk_i);
      #(DLY);
    end
  endtask

  initial begin
    wait (rst_ni === 1'b1);
    @(posedge clk_i);
    forever begin
      logic [7:0] rx_b;
      @(negedge uart_tx_o);
      if (rst_ni === 1'b1) begin
        repeat (CLKS_PER_BIT / 2) @(posedge clk_i);
        if (uart_tx_o === 1'b0) begin
          for (int b = 0; b < 8; b++) begin
            repeat (CLKS_PER_BIT) @(posedge clk_i);
            rx_b[b] = uart_tx_o;
          end
          repeat (CLKS_PER_BIT) @(posedge clk_i);
          if (uart_tx_o !== 1'b1) begin
            errors++;
            $display("FAIL UART TX framing error (missing stop bit) @%0t", $time);
          end else begin
            tx_mon_q.push_back(byte'(rx_b));
          end
        end
      end
    end
  end

  task automatic uart_send_byte(byte b);
    begin
      uart_rx_i = 1'b0;
      tick(CLKS_PER_BIT);
      for (int i = 0; i < 8; i++) begin
        uart_rx_i = b[i];
        tick(CLKS_PER_BIT);
      end
      uart_rx_i = 1'b1;
      tick(CLKS_PER_BIT);
    end
  endtask

  task automatic uart_send_cmd_frame(logic [7:0] cmd, logic signed [IN_W-1:0] phi_code);
    begin
      host_cmd_opcode = cmd;
      if (cmd == CMD_CALC) begin
        host_req_angle_rad = $itor(phi_code) / ASCALE;
        host_req_angle_deg = host_req_angle_rad * 180.0 / PI;
      end else begin
        host_req_angle_rad = 0.0;
        host_req_angle_deg = 0.0;
      end
      uart_send_byte(byte'(cmd));
      uart_send_byte(byte'(phi_code[15:8]));
      uart_send_byte(byte'(phi_code[7:0]));
      n_cmd_sent++;
    end
  endtask

  task automatic wait_tx_packet(output real cos_hw, output real sin_hw, input int max_wait_cycles = 1500000);
    int waited;
    logic signed [15:0] cos_raw, sin_raw;
    begin
      waited = 0;
      while (tx_mon_q.size() < 4 && waited < max_wait_cycles) begin
        tick(1);
        waited++;
      end
      if (tx_mon_q.size() < 4) begin
        errors++;
        cos_hw       = 0.0;
        sin_hw       = 0.0;
        rx_cos_q2_14 = 16'sd0;
        rx_sin_q2_14 = 16'sd0;
        rx_cos_real  = 0.0;
        rx_sin_real  = 0.0;
        rx_mag_sq    = 0.0;
        $display("FAIL [Stage %0d] timeout waiting 4-byte UART TX packet (got %0d bytes) @%0t",
                 demo_stage_id, tx_mon_q.size(), $time);
      end else begin
        cos_raw[15:8]  = tx_mon_q.pop_front();
        cos_raw[7:0]   = tx_mon_q.pop_front();
        sin_raw[15:8]  = tx_mon_q.pop_front();
        sin_raw[7:0]   = tx_mon_q.pop_front();
        cos_hw         = $itor(cos_raw) / OSCALE;
        sin_hw         = $itor(sin_raw) / OSCALE;
        rx_cos_q2_14   = cos_raw;
        rx_sin_q2_14   = sin_raw;
        rx_cos_real    = cos_hw;
        rx_sin_real    = sin_hw;
        rx_mag_sq      = (cos_hw * cos_hw) + (sin_hw * sin_hw);
        pkt_rx_strobe  = 1'b1;
        tick(1);
        pkt_rx_strobe  = 1'b0;
        n_pkt_recv++;
      end
    end
  endtask

  task automatic run_calc_angle(input int stage_num, input real angle_rad, input string label);
    logic signed [IN_W-1:0] code;
    real ang_q, deg_q, ch, sh, exp_c, exp_s, mag_sq;
    begin
      code  = to_code(angle_rad);
      ang_q = $itor(code) / ASCALE;
      deg_q = ang_q * 180.0 / PI;
      uart_send_cmd_frame(CMD_CALC, code);
      wait_tx_packet(ch, sh);

      exp_c  = $cos(ang_q);
      exp_s  = $sin(ang_q);
      mag_sq = ch * ch + sh * sh;

      n_checks++;
      if (led_o[1:0] !== 2'b10) begin
        errors++;
        $display("FAIL [Stage %0d | %s] LED mismatch led_o=%3b (expected x10: tx_req=0, done=1) @%0t",
                 stage_num, label, led_o, $time);
      end

      n_checks++;
      if (rabs(ch - exp_c) > TOL ||
          rabs(sh - exp_s) > TOL ||
          rabs(mag_sq - 1.0) > TOL_ID) begin
        errors++;
        $display("FAIL [Stage %0d | %s] ang=%0.6f cos=%0.6f(exp %0.6f) sin=%0.6f(exp %0.6f) mag_sq=%0.6f",
                 stage_num, label, ang_q, ch, exp_c, sh, exp_s, mag_sq);
      end else begin
        $display("[DEMO Stage %0d] %-10s | rad=%8.4f (%7.2f deg) | cos=%9.6f (exp %9.6f) | sin=%9.6f (exp %9.6f) | |v|^2=%8.6f | led=%03b | OK",
                 stage_num, label, ang_q, deg_q, ch, exp_c, sh, exp_s, mag_sq, led_o);
      end
    end
  endtask

  initial begin
    $display("=====================================================================");
    $display("TB_CORDIC_TOP_NEXYS7_DEMO (16-bit): 4-Stage Pure-UART Demo @100MHz");
    $display("=====================================================================");

    // Stage 1: Reset
    demo_stage_id   = 3'd1;
    demo_stage_name = "1_RESET           ";
    t_err0          = errors;
    $display("--- Stage 1: %s", demo_stage_name);
    rst_ni    = 1'b0;
    uart_rx_i = 1'b1;
    tick(40);

    n_checks++;
    if (led_o !== 3'b000) begin
      errors++;
      $display("FAIL [Stage 1 | RESET] Expected led_o === 3'b000, got %3b @%0t", led_o, $time);
    end else begin
      $display("[DEMO Stage 1 | RESET] rst_ni=0 for 40 cycles (>250 ns) | led_o=%3b | OK", led_o);
    end

    rst_ni = 1'b1;
    tick(20);
    $display("Stage 1 (%s) : %s (%0d errors)", demo_stage_name,
             (errors == t_err0) ? "PASS" : "FAIL", errors - t_err0);

    // Stage 2: Manual Angles (includes >PI angle inside +-4 rad Q3.13)
    demo_stage_id   = 3'd2;
    demo_stage_name = "2_MANUAL_ANGLES   ";
    t_err0          = errors;
    $display("--- Stage 2: %s", demo_stage_name);
    run_calc_angle(2,  0.0,       "0.0");
    run_calc_angle(2,  PI / 4.0,  "PI/4");
    run_calc_angle(2,  PI / 2.0,  "PI/2");
    run_calc_angle(2, -PI / 3.0,  "NEG_PI/3");
    run_calc_angle(2,  PI,        "PI");
    run_calc_angle(2,  1.15 * PI, "1.15*PI");
    $display("Stage 2 (%s) : %s (%0d errors)", demo_stage_name,
             (errors == t_err0) ? "PASS" : "FAIL", errors - t_err0);

    // Stage 3: Auto Host Sweep across [-3.95, +3.95] rad
    demo_stage_id   = 3'd3;
    demo_stage_name = "3_AUTO_HOST_SWEEP ";
    t_err0          = errors;
    $display("--- Stage 3: %s", demo_stage_name);
    begin
      real   ang;
      string lbl;
      for (int i = 0; i < N_DEMO_SWEEP; i++) begin
        ang = -3.95 + (7.90 * $itor(i)) / $itor(N_DEMO_SWEEP - 1);
        $sformat(lbl, "SWEEP_%02d", i);
        run_calc_angle(3, ang, lbl);
      end
    end
    $display("Stage 3 (%s) : %s (%0d errors)", demo_stage_name,
             (errors == t_err0) ? "PASS" : "FAIL", errors - t_err0);

    // Stage 4: CmdNop, Invalid Opcode, and Recovery
    demo_stage_id   = 3'd4;
    demo_stage_name = "4_NOP_AND_RECOVERY";
    t_err0          = errors;
    $display("--- Stage 4: %s", demo_stage_name);

    uart_send_cmd_frame(CMD_NOP, '0);
    tick(CLKS_PER_BIT * 65);
    n_checks++;
    if (tx_mon_q.size() != 0 || led_o[1] !== 1'b0) begin
      errors++;
      $display("FAIL [Stage 4 | NOP] Expected 0 TX bytes and led_o[1]=0, got bytes=%0d led=%3b",
               tx_mon_q.size(), led_o);
      tx_mon_q.delete();
    end else begin
      $display("[DEMO Stage 4] CMD_NOP (0x00) cleared done LED | led_o=%3b | 0 TX bytes | OK", led_o);
    end

    uart_send_cmd_frame(8'h02, to_code(0.5));
    tick(CLKS_PER_BIT * 65);
    n_checks++;
    if (tx_mon_q.size() != 0) begin
      errors++;
      $display("FAIL [Stage 4 | INVALID] Leaked %0d TX bytes on unknown opcode 0x02", tx_mon_q.size());
      tx_mon_q.delete();
    end else begin
      $display("[DEMO Stage 4] Unknown opcode (0x02) safely ignored | 0 TX bytes | OK");
    end

    run_calc_angle(4, -PI / 4.0, "REC_-PI/4");
    run_calc_angle(4,  PI / 6.0, "REC_+PI/6");

    tick(20);
    n_checks++;
    if (tx_mon_q.size() != 0) begin
      errors++;
      $display("FAIL [Stage 4 | RECOVERY] %0d unexpected trailing UART TX bytes", tx_mon_q.size());
      tx_mon_q.delete();
    end else begin
      $display("[DEMO Stage 4] 0 unexpected trailing UART TX bytes | OK");
    end
    $display("Stage 4 (%s) : %s (%0d errors)", demo_stage_name,
             (errors == t_err0) ? "PASS" : "FAIL", errors - t_err0);

    $display("=====================================================================");
    if (errors == 0) begin
      $display("TB_CORDIC_TOP_NEXYS7_DEMO: ALL 4 STAGES PASSED (%0d checks, %0d pkts, 0 errors)",
               n_checks, n_pkt_recv);
    end else begin
      $display("TB_CORDIC_TOP_NEXYS7_DEMO: FAILED (%0d errors / %0d checks, %0d pkts)",
               errors, n_checks, n_pkt_recv);
    end
    $display("=====================================================================");
    $finish;
  end

endmodule
