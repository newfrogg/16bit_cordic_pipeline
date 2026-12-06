//-----------------------------------------------------------------------------
// tb_cordic_top_nexys7_vivado : Vivado XSim integration TB for cordic_top_nexys7
//
// Verifies the 16-bit pure-UART SoC wrapper (3-byte RX
// Q3.13 angle input, 4-byte TX Q2.14 cos/sin output, 19-cycle CORDIC pipeline
// + real Xilinx axi_uartlite_0 + 2-FF reset synchronizer + AXI4-Lite Master FSM,
// zero DDS IP) at 100 MHz (CLK_PERIOD = 10.0 ns, 115200 baud ->
// CALC_RATIO(100M, 115200) = 54, CLKS_PER_BIT = 54 * 16 = 864):
//
//   TP1 : 2-FF Reset synchronizer release & initial status poll (0x8)
//   TP2 : AXI4-Lite protocol compliance under real IP multi-cycle wait-states
//   TP3 : Manual standard angles & Q3.13 auto-normalization (+-4 rad)
//   TP4 : Boundary / extreme 16-bit Q3.13 codes
//   TP5 : AUTO host continuous sweep across [-3.95, +3.95] rad
//   TP6 : CmdNop (0x00) and invalid opcodes (0x02/0xFF) -> 0 leaked TX -> recovery
//   TP7 : Full-duplex RX preemption while TX packet is active (natural burst)
//   TP8 : TX FIFO full backpressure (axi_rdata[3] == 1, natural 16B FIFO fill)
//   TP9 : Partial 3-byte frame interruption & reset recovery
//-----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_cordic_top_nexys7_vivado;

  localparam int  WIDTH        = 16;
  localparam int  FRAC         = 14;
  localparam int  ANG_FRAC     = 13;
  localparam int  PHI_INT      = 2;
  localparam int  ITER         = 14;
  localparam int  PIPE_STEP    = 1;
  localparam int  GUARD        = 2;
  localparam int  IN_W         = PHI_INT + ANG_FRAC + 1; // 16-bit Q3.13
  // axi_uartlite_0: C_S_AXI_ACLK_FREQ_HZ=100000000, C_BAUDRATE=115200
  // CALC_RATIO(100_000_000, 115200) = 54; 16 oversampling ticks/bit -> 54*16 = 864
  localparam int  CLKS_PER_BIT = 864;
  localparam real CLK_PERIOD   = 10.0;              // 100 MHz clock
  localparam real DLY          = CLK_PERIOD / 2.0;  // 5.0 ns
  localparam real PI           = 3.14159265358979323846;
  localparam real ASCALE       = 2.0 ** ANG_FRAC;   // 8192.0
  localparam real OSCALE       = 2.0 ** FRAC;       // 16384.0
  localparam real TOL          = 1.1 * (2.0 ** (1 - ITER)) + (6.0 + 8.0 / (2.0 ** GUARD)) / OSCALE;
  localparam real TOL_ID       = 2.5 * TOL;

  localparam logic [7:0] CMD_NOP  = 8'h00;
  localparam logic [7:0] CMD_CALC = 8'h01;
  localparam int         TP5_SWEEP_N = 17;
  localparam int         TP7_BURST_N = 16;
  localparam int         TP8_BURST_N = 16;

  logic       clk_i     = 1'b0;
  logic       rst_ni    = 1'b0;
  logic       uart_rx_i = 1'b1;
  logic       uart_tx_o;
  logic [2:0] led_o;

  cordic_top_nexys7 #(
    .Width      (WIDTH),
    .Frac       (FRAC),
    .AngFrac    (ANG_FRAC),
    .PhiInt     (PHI_INT),
    .Iterations (ITER),
    .PipeStep   (PIPE_STEP),
    .Guard      (GUARD)
  ) dut (
    .clk_i     (clk_i),
    .rst_ni    (rst_ni),
    .uart_rx_i (uart_rx_i),
    .uart_tx_o (uart_tx_o),
    .led_o     (led_o)
  );

  always #(CLK_PERIOD / 2.0) clk_i = ~clk_i;

  // Global simulation timeout watchdog (800 ms)
  initial begin
    #800_000_000;
    $display("TB_CORDIC_TOP_NEXYS7_VIVADO: TIMEOUT @%0t", $time);
    $finish;
  end

  // Scoreboard & Counters
  int  errors     = 0;
  int  n_checks   = 0;
  int  n_cmd_sent = 0;
  int  n_pkt_recv = 0;
  int  t_err0     = 0;
  byte tx_mon_q [$];

  // Protocol & Coverage Observers
  bit  seen_rx_preempt_tx = 1'b0;
  bit  seen_tx_full_wait  = 1'b0;
  bit  seen_ar_wait       = 1'b0;
  bit  seen_aw_wait       = 1'b0;
  bit  seen_w_wait        = 1'b0;

  // ---------------------------------------------------------------------------
  // Helper Functions & Clock Stepping
  // ---------------------------------------------------------------------------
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

  // ---------------------------------------------------------------------------
  // Background UART TX Monitor (Captures all bytes from dut.uart_tx_o)
  // ---------------------------------------------------------------------------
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

  // ---------------------------------------------------------------------------
  // UART Host BFM Tasks (8N1 LSB-first, 3-Byte Big-Endian Command Frames)
  // ---------------------------------------------------------------------------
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
      uart_send_byte(byte'(cmd));
      uart_send_byte(byte'(phi_code[15:8]));
      uart_send_byte(byte'(phi_code[7:0]));
      n_cmd_sent++;
    end
  endtask

  task automatic wait_tx_packet(output real cos_hw, output real sin_hw, input int max_wait_cycles = 400000);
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
        cos_hw = 0.0;
        sin_hw = 0.0;
        $display("FAIL timeout waiting 4-byte UART TX packet (got %0d bytes) @%0t", tx_mon_q.size(), $time);
      end else begin
        cos_raw[15:8] = tx_mon_q.pop_front();
        cos_raw[7:0]  = tx_mon_q.pop_front();
        sin_raw[15:8] = tx_mon_q.pop_front();
        sin_raw[7:0]  = tx_mon_q.pop_front();
        cos_hw = $itor(cos_raw) / OSCALE;
        sin_hw = $itor(sin_raw) / OSCALE;
        n_pkt_recv++;
      end
    end
  endtask

  task automatic check_angle_result(real ang, real cos_hw, real sin_hw, string tag);
    real exp_c, exp_s;
    begin
      exp_c = $cos(ang);
      exp_s = $sin(ang);
      n_checks++;
      if (rabs(cos_hw - exp_c) > TOL ||
          rabs(sin_hw - exp_s) > TOL ||
          rabs(cos_hw * cos_hw + sin_hw * sin_hw - 1.0) > TOL_ID) begin
        errors++;
        $display("FAIL [%s] ang=%0.6f cos got=%0.6f exp=%0.6f | sin got=%0.6f exp=%0.6f",
                 tag, ang, cos_hw, exp_c, sin_hw, exp_s);
      end
    end
  endtask

  task automatic send_calc_and_check(logic signed [IN_W-1:0] code, string tag);
    real ang, ch, sh;
    begin
      ang = $itor(code) / ASCALE;
      uart_send_cmd_frame(CMD_CALC, code);
      wait_tx_packet(ch, sh);
      check_angle_result(ang, ch, sh, tag);
    end
  endtask

  // ---------------------------------------------------------------------------
  // 5 Cycle-Accurate Protocol & Invariant Checks + Coverage Observers
  // ---------------------------------------------------------------------------
  logic        prev_rst_sync_n = 1'b0;
  logic        prev_arvalid, prev_arready;
  logic [3:0]  prev_araddr;
  logic        prev_awvalid, prev_awready;
  logic [3:0]  prev_awaddr;
  logic        prev_wvalid, prev_wready;
  logic [31:0] prev_wdata;
  logic [2:0]  prev_state;
  logic        prev_rvalid, prev_rready, prev_rdata3;

  always @(posedge clk_i) begin
    if (dut.rst_sync_n && prev_rst_sync_n) begin
      // Check 1: AXI4-Lite Read Address channel stability
      if (prev_arvalid && !prev_arready) begin
        if (!(dut.axi_arvalid_q && (dut.axi_araddr_q == prev_araddr))) begin
          errors++;
          $display("SVA FAIL: AXI AR channel unstable while arready=0 @%0t", $time);
        end
      end

      // Check 2: AXI4-Lite Write Address channel stability
      if (prev_awvalid && !prev_awready) begin
        if (!(dut.axi_awvalid_q && (dut.axi_awaddr_q == prev_awaddr))) begin
          errors++;
          $display("SVA FAIL: AXI AW channel unstable while awready=0 @%0t", $time);
        end
      end

      // Check 3: AXI4-Lite Write Data channel stability
      if (prev_wvalid && !prev_wready) begin
        if (!(dut.axi_wvalid_q && (dut.axi_wdata_q == prev_wdata))) begin
          errors++;
          $display("SVA FAIL: AXI W channel unstable while wready=0 @%0t", $time);
        end
      end

      // Check 4: Never enter StWriteTx (3'd4) when TX FIFO Full (axi_rdata[3] == 1)
      if (prev_state == 3'd1 && prev_rvalid && prev_rready && prev_rdata3) begin
        if (3'(dut.state_q) == 3'd4) begin
          errors++;
          $display("SVA FAIL: Entered StWriteTx while TX FIFO Full (rdata[3]=1) @%0t", $time);
        end
      end

      // Check 5: Byte counters within bounds
      if (dut.rx_byte_cnt_q > 2'd2 || dut.tx_byte_cnt_q > 3'd4) begin
        errors++;
        $display("SVA FAIL: Byte counter out of bounds rx=%0d tx=%0d @%0t",
                 dut.rx_byte_cnt_q, dut.tx_byte_cnt_q, $time);
      end

      // Functional coverage observers
      if (3'(dut.state_q) == 3'd1 && dut.axi_rvalid && dut.axi_rready_q &&
          dut.axi_rdata[0] && dut.tx_req_q) begin
        seen_rx_preempt_tx = 1'b1;
      end
      if (3'(dut.state_q) == 3'd1 && dut.axi_rvalid && dut.axi_rready_q &&
          !dut.axi_rdata[0] && dut.tx_req_q && dut.axi_rdata[3]) begin
        seen_tx_full_wait = 1'b1;
      end
      if (dut.axi_arvalid_q && !dut.axi_arready) seen_ar_wait = 1'b1;
      if (dut.axi_awvalid_q && !dut.axi_awready) seen_aw_wait = 1'b1;
      if (dut.axi_wvalid_q  && !dut.axi_wready)  seen_w_wait  = 1'b1;
    end

    prev_rst_sync_n <= dut.rst_sync_n;
    prev_arvalid    <= dut.axi_arvalid_q;
    prev_arready    <= dut.axi_arready;
    prev_araddr     <= dut.axi_araddr_q;
    prev_awvalid    <= dut.axi_awvalid_q;
    prev_awready    <= dut.axi_awready;
    prev_awaddr     <= dut.axi_awaddr_q;
    prev_wvalid     <= dut.axi_wvalid_q;
    prev_wready     <= dut.axi_wready;
    prev_wdata      <= dut.axi_wdata_q;
    prev_state      <= 3'(dut.state_q);
    prev_rvalid     <= dut.axi_rvalid;
    prev_rready     <= dut.axi_rready_q;
    prev_rdata3     <= dut.axi_rdata[3];
  end

  // ---------------------------------------------------------------------------
  // Test Framing Helpers
  // ---------------------------------------------------------------------------
  task automatic begin_test(string name);
    begin
      tick(20);
      tx_mon_q.delete();
      t_err0 = errors;
      $display("--- %s", name);
    end
  endtask

  task automatic end_test(string name);
    begin
      tick(20);
      if (tx_mon_q.size() != 0) begin
        errors++;
        $display("FAIL [%s] %0d unexpected trailing UART TX bytes", name, tx_mon_q.size());
        tx_mon_q.delete();
      end
      $display("%s : %s (%0d errors)", name, (errors == t_err0) ? "PASS" : "FAIL", errors - t_err0);
    end
  endtask

  // ---------------------------------------------------------------------------
  // Test Cases TP1 .. TP9
  // ---------------------------------------------------------------------------

  // TP1: 2-FF Reset Synchronizer & Initialization
  task automatic tp1_reset_init;
    begin
      t_err0 = errors;
      $display("--- TP1 2-FF Reset synchronizer & initialization");
      rst_ni    = 1'b0;
      uart_rx_i = 1'b1;
      tick(25);
      n_checks++;
      if (dut.rst_sync_n !== 1'b0 || 3'(dut.state_q) !== 3'd0 || dut.tx_req_q !== 1'b0 ||
          dut.done_flag_q !== 1'b0 || led_o !== 3'b000) begin
        errors++;
        $display("FAIL [TP1] Reset state invalid: rst_sync_n=%b state=%0d tx_req=%b done=%b led=%b",
                 dut.rst_sync_n, dut.state_q, dut.tx_req_q, dut.done_flag_q, led_o);
      end
      rst_ni = 1'b1;
      tick(1);
      n_checks++;
      if (dut.rst_sync_n !== 1'b0 || 3'(dut.state_q) !== 3'd0) begin
        errors++;
        $display("FAIL [TP1] Expected rst_sync_n held low for 1st edge after rst_ni=1, got rst_sync_n=%b state=%0d",
                 dut.rst_sync_n, dut.state_q);
      end
      tick(1);
      n_checks++;
      if (dut.rst_sync_n !== 1'b1 || 3'(dut.state_q) !== 3'd0) begin
        errors++;
        $display("FAIL [TP1] Expected 2-FF sync reset release on 2nd edge, got rst_sync_n=%b state=%0d",
                 dut.rst_sync_n, dut.state_q);
      end
      tick(1);
      n_checks++;
      if (dut.axi_araddr_q !== 4'h8 || dut.axi_arvalid_q !== 1'b1) begin
        errors++;
        $display("FAIL [TP1] Expected initial poll to 0x8 on 3rd edge, got araddr=%h arvalid=%b",
                 dut.axi_araddr_q, dut.axi_arvalid_q);
      end
      tick(20);
      $display("TP1 : %s (%0d errors)", (errors == t_err0) ? "PASS" : "FAIL", errors - t_err0);
    end
  endtask

  // TP2: AXI4-Lite Multi-Cycle Slave Handshake Compliance (Real IP Wait-States)
  task automatic tp2_axi_wait_states;
    begin
      begin_test("TP2 AXI4-Lite multi-cycle slave handshake compliance");
      seen_ar_wait = 1'b0;
      seen_aw_wait = 1'b0;
      seen_w_wait  = 1'b0;
      send_calc_and_check(to_code(PI / 4.0), "TP2_pi_4");
      send_calc_and_check(to_code(-PI / 3.0), "TP2_neg_pi_3");
      n_checks++;
      if (!seen_ar_wait || !seen_aw_wait || !seen_w_wait) begin
        errors++;
        $display("FAIL [TP2] Expected multi-cycle AXI slave wait-states (ar=%b aw=%b w=%b)",
                 seen_ar_wait, seen_aw_wait, seen_w_wait);
      end
      end_test("TP2");
    end
  endtask

  // TP3: Manual Standard Angles & Q3.13 Wrap Range (-3.9..+3.9)
  task automatic tp3_manual_angles;
    real angles [13];
    begin
      angles[0]  = 0.0;
      angles[1]  = PI / 6.0;
      angles[2]  = PI / 4.0;
      angles[3]  = PI / 2.0;
      angles[4]  = -PI / 2.0;
      angles[5]  = PI;
      angles[6]  = -PI;
      angles[7]  = 1.1 * PI;
      angles[8]  = -1.1 * PI;
      angles[9]  = 1.24 * PI;
      angles[10] = -1.24 * PI;
      angles[11] = 3.9;
      angles[12] = -3.9;
      begin_test("TP3 Manual angles & Q3.13 auto-normalization (+-4 rad)");
      for (int i = 0; i < 13; i++) begin
        send_calc_and_check(to_code(angles[i]), "TP3");
        if (led_o[1:0] !== 2'b10) begin
          errors++;
          $display("FAIL [TP3] LED status mismatch led_o=%b (expected x10: tx_req=0, done=1)", led_o);
        end
      end
      end_test("TP3");
    end
  endtask

  // TP4: Extreme 16-bit Q3.13 Codes
  task automatic tp4_extreme_codes;
    begin
      begin_test("TP4 Extreme 16-bit Q3.13 boundary codes");
      send_calc_and_check({1'b0, {(IN_W-1){1'b1}}}, "TP4_max");
      send_calc_and_check($signed({1'b1, {(IN_W-1){1'b0}}}), "TP4_min");
      send_calc_and_check('0, "TP4_zero");
      send_calc_and_check(IN_W'(1), "TP4_plus1");
      send_calc_and_check(-IN_W'(1), "TP4_minus1");
      send_calc_and_check({1'b0, {(IN_W-2){1'b1}}, 1'b0}, "TP4_max_m1");
      send_calc_and_check($signed({1'b1, {(IN_W-2){1'b0}}, 1'b1}), "TP4_min_p1");
      end_test("TP4");
    end
  endtask

  // TP5: AUTO Host Continuous Sweep Across [-3.95, +3.95] rad (17 points, paced 1 TX pkt time)
  task automatic tp5_auto_host_sweep;
    real                    ang, ch, sh, prev_ch, prev_sh;
    real                    ang_q [TP5_SWEEP_N];
    logic signed [IN_W-1:0] code;
    int                     distinct_cnt;
    begin
      begin_test("TP5 AUTO host continuous sweep across [-3.95, +3.95] rad");
      distinct_cnt = 0;
      prev_ch      = 99.0;
      prev_sh      = 99.0;

      for (int i = 0; i < TP5_SWEEP_N; i++) begin
        ang      = -3.95 + (7.90 * $itor(i)) / $itor(TP5_SWEEP_N - 1);
        code     = to_code(ang);
        ang_q[i] = $itor(code) / ASCALE;
        uart_send_cmd_frame(CMD_CALC, code);
        // Pace by 1 TX byte time (+ margin) between frames so 4B TX drains 1:1 with 0 FIFO buildup
        if (i < (TP5_SWEEP_N - 1)) begin
          tick(CLKS_PER_BIT * 10 + 150);
        end
      end

      for (int i = 0; i < TP5_SWEEP_N; i++) begin
        wait_tx_packet(ch, sh);
        check_angle_result(ang_q[i], ch, sh, "TP5_sweep");
        if (rabs(ch - prev_ch) > 1.0e-3 || rabs(sh - prev_sh) > 1.0e-3) begin
          distinct_cnt++;
        end
        prev_ch = ch;
        prev_sh = sh;
      end
      n_checks++;
      if (distinct_cnt < (TP5_SWEEP_N - 1)) begin
        errors++;
        $display("FAIL [TP5] Sweep trajectory had too few distinct samples (%0d/%0d)",
                 distinct_cnt, TP5_SWEEP_N);
      end
      end_test("TP5");
    end
  endtask

  // TP6: CmdNop (0x00) and Invalid Opcodes (0x02/0xFF) -> 0 Leaked TX -> Valid CmdCalc Recovery
  task automatic tp6_nop_and_invalid_opcodes;
    begin
      begin_test("TP6 CmdNop (0x00) & invalid opcodes (0x02/0xFF) -> 0 leaked TX -> recovery");
      send_calc_and_check(to_code(0.75), "TP6_pre_calc");
      if (led_o[1:0] !== 2'b10) begin
        errors++;
        $display("FAIL [TP6] Expected led_o[1:0]==2'b10 after pre-calc, got %b", led_o);
      end

      // CmdNop (0x00) clears done_flag_q and produces 0 TX bytes
      uart_send_cmd_frame(CMD_NOP, to_code(1.23));
      tick(60000);
      n_checks++;
      if (tx_mon_q.size() != 0 || led_o[1] !== 1'b0 || dut.uart_start_q !== 1'b0) begin
        errors++;
        $display("FAIL [TP6] CmdNop mismatch: tx_bytes=%0d led[1]=%b uart_start=%b",
                 tx_mon_q.size(), led_o[1], dut.uart_start_q);
        tx_mon_q.delete();
      end

      // Invalid opcodes (0x02, 0xFF) must be safely ignored with 0 leaked TX bytes
      uart_send_cmd_frame(8'h02, to_code(0.5));
      uart_send_cmd_frame(8'hFF, to_code(-0.5));
      tick(60000);
      n_checks++;
      if (tx_mon_q.size() != 0) begin
        errors++;
        $display("FAIL [TP6] Leaked %0d TX bytes on invalid opcodes 0x02/0xFF", tx_mon_q.size());
        tx_mon_q.delete();
      end

      send_calc_and_check(to_code(-1.25), "TP6_recovery");
      if (led_o[1:0] !== 2'b10) begin
        errors++;
        $display("FAIL [TP6] LED[1:0] did not return to 2'b10 on recovery, got %b", led_o);
      end
      end_test("TP6");
    end
  endtask

  // TP7: Full-Duplex RX Preemption While TX Packet is Active (Natural Burst)
  // Sending 16 back-to-back CmdCalc frames (3B RX=25,920 cyc vs 4B TX=34,560 cyc)
  // grows TX FIFO occupancy by +1 byte/frame until frame 15/16 fills the 16-byte
  // hardware TX FIFO and holds tx_req_q=1 for ~8,640+ cycles (< 25,920 so 0 drops)
  // while frame 16 RX bytes arrive every 8,640 cycles and preempt tx_req_q.
  task automatic tp7_full_duplex_preempt;
    real                    ang, ch, sh;
    real                    ang_q [TP7_BURST_N];
    logic signed [IN_W-1:0] code;
    begin
      begin_test("TP7 Full-duplex RX preemption during active TX (natural burst)");
      seen_rx_preempt_tx = 1'b0;

      for (int i = 0; i < TP7_BURST_N; i++) begin
        ang      = -2.5 + (5.0 * $itor(i)) / $itor(TP7_BURST_N - 1);
        code     = to_code(ang);
        ang_q[i] = $itor(code) / ASCALE;
        uart_send_cmd_frame(CMD_CALC, code);
      end

      for (int p = 0; p < TP7_BURST_N; p++) begin
        wait_tx_packet(ch, sh);
        check_angle_result(ang_q[p], ch, sh, "TP7_burst");
      end

      tick(20000);
      n_checks++;
      if (!seen_rx_preempt_tx) begin
        errors++;
        $display("FAIL [TP7] Did not observe RX preemption during active tx_req_q");
      end
      end_test("TP7");
    end
  endtask

  // TP8: TX FIFO Full Backpressure (axi_rdata[3] == 1, Natural 16-Byte FIFO Fill)
  task automatic tp8_tx_fifo_full;
    real                    ang, ch, sh;
    real                    ang_q [TP8_BURST_N];
    logic signed [IN_W-1:0] code;
    begin
      begin_test("TP8 TX FIFO full backpressure (axi_rdata[3] == 1, natural fill)");
      seen_tx_full_wait = 1'b0;

      for (int i = 0; i < TP8_BURST_N; i++) begin
        ang      = -3.0 + (6.0 * $itor(i)) / $itor(TP8_BURST_N - 1);
        code     = to_code(ang);
        ang_q[i] = $itor(code) / ASCALE;
        uart_send_cmd_frame(CMD_CALC, code);
      end

      // Immediately after the 16th frame, TX FIFO is full (18 bytes in flight:
      // 16 in FIFO + 2 held in tx_shift_q) so tx_req_q and led_o[0] remain asserted
      // under real axi_rdata[3]==1 backpressure.
      tick(300);
      n_checks++;
      if (dut.tx_req_q !== 1'b1 || led_o[0] !== 1'b1) begin
        errors++;
        $display("FAIL [TP8] Expected tx_req_q=1 and led_o[0]=1 under TX FIFO full: tx_req=%b led[0]=%b",
                 dut.tx_req_q, led_o[0]);
      end
      n_checks++;
      if (!seen_tx_full_wait) begin
        errors++;
        $display("FAIL [TP8] FSM did not observe TX FIFO Full status bit[3]");
      end

      for (int p = 0; p < TP8_BURST_N; p++) begin
        wait_tx_packet(ch, sh);
        check_angle_result(ang_q[p], ch, sh, "TP8_burst");
      end

      tick(20000);
      if (led_o[1:0] !== 2'b10) begin
        errors++;
        $display("FAIL [TP8] Expected led_o[1:0]==2'b10 after TX FIFO drain, got %b", led_o);
      end
      end_test("TP8");
    end
  endtask

  // TP9: Partial 3-Byte Frame Interruption & Reset Recovery
  task automatic tp9_partial_frame_reset;
    begin
      begin_test("TP9 Partial 3-byte frame interruption & reset recovery");
      uart_send_byte(byte'(CMD_CALC));
      uart_send_byte(8'h04);
      tick(100);

      n_checks++;
      if (dut.rx_byte_cnt_q !== 2'd2 || dut.uart_start_q !== 1'b0 || tx_mon_q.size() !== 0) begin
        errors++;
        $display("FAIL [TP9] Partial frame state wrong: rx_cnt=%0d start=%b tx_bytes=%0d",
                 dut.rx_byte_cnt_q, dut.uart_start_q, tx_mon_q.size());
      end

      rst_ni = 1'b0;
      tick(20);
      n_checks++;
      if (dut.rst_sync_n !== 1'b0 || dut.rx_byte_cnt_q !== 2'd0) begin
        errors++;
        $display("FAIL [TP9] Reset failed: rst_sync_n=%b rx_byte_cnt_q=%0d",
                 dut.rst_sync_n, dut.rx_byte_cnt_q);
      end
      rst_ni = 1'b1;
      tick(20);

      n_checks++;
      if (dut.rst_sync_n !== 1'b1 || dut.rx_byte_cnt_q !== 2'd0) begin
        errors++;
        $display("FAIL [TP9] Post-reset state invalid: rst_sync_n=%b rx_byte_cnt_q=%0d",
                 dut.rst_sync_n, dut.rx_byte_cnt_q);
      end

      send_calc_and_check(to_code(0.25), "TP9_recovery");
      end_test("TP9");
    end
  endtask

  // ---------------------------------------------------------------------------
  // Main Test Sequence
  // ---------------------------------------------------------------------------
  initial begin
    tp1_reset_init();
    tp2_axi_wait_states();
    tp3_manual_angles();
    tp4_extreme_codes();
    tp5_auto_host_sweep();
    tp6_nop_and_invalid_opcodes();
    tp7_full_duplex_preempt();
    tp8_tx_fifo_full();
    tp9_partial_frame_reset();

    $display("=====================================================================");
    if (errors == 0) begin
      $display("TB_CORDIC_TOP_NEXYS7_VIVADO: ALL TESTS PASSED (%0d checks, %0d cmds, %0d pkts, 0 errors)",
               n_checks, n_cmd_sent, n_pkt_recv);
    end else begin
      $display("TB_CORDIC_TOP_NEXYS7_VIVADO: FAILED (%0d errors / %0d checks)", errors, n_checks);
    end
    $display("=====================================================================");
    $finish;
  end

endmodule
