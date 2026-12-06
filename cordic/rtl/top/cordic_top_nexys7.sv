// =============================================================================
// File Name     : cordic_top_nexys7.sv (16-bit Q3.13 / Q2.14 Core)
// Module Name   : cordic_top_nexys7
// Target Device : Digilent Nexys A7-100T (Artix-7 XC7A100T-1CSG324C)
// Description   : Pure UART-Controlled Top-Level SoC Wrapper for 16-bit
//                 Pipelined CORDIC (cordic_pipeline), zero DDS IP.
//                 Integrates a 2-FF async-assert/sync-deassert reset
//                 synchronizer, Xilinx AXI Uartlite IP (driven by AXI4-Lite
//                 Master FSM with RX priority over TX), and the 19-cycle
//                 pipelined 16-bit multiplier-less CORDIC core.
//                 - Host PC sends 3-byte frame: [Cmd(8b), Angle_Q3_13(16b)]
//                   * Cmd = 0x01 (CmdCalc): Compute sin/cos for Angle_Q3_13
//                   * Cmd = 0x00 (CmdNop) : Clear done LED, no computation
//                   * Unknown opcodes     : Safely ignored (no TX packet)
//                 - FPGA returns 4-byte frame:
//                   [Cos_Q2_14(16b), Sin_Q2_14(16b)]
// =============================================================================

`timescale 1ns / 1ps

module cordic_top_nexys7 #(
  parameter int unsigned Width      = 16,  // Signed Q2.14 output format
  parameter int unsigned Frac       = 14,  // Output fractional bits
  parameter int unsigned AngFrac    = 13,  // Input phase fractional bits (Q3.13)
  parameter int unsigned PhiInt     = 2,   // Input range +-2^2 = +-4 rad (covers +-PI)
  parameter int unsigned Iterations = 14,  // CORDIC stages (1..16)
  parameter int unsigned PipeStep   = 1,   // Rotations per pipeline stage
  parameter int unsigned Guard      = 2    // Internal extra guard LSBs
) (
  input  logic       clk_i,       // System clock (Pin E3)
  input  logic       rst_ni,      // Active-Low CPU_RESETN button (Pin C12)

  // Physical USB-UART Pins (Host PC <-> FPGA via FTDI Bridge)
  input  logic       uart_rx_i,   // FTDI TX -> FPGA RX (Pin C4)
  output logic       uart_tx_o,   // FPGA TX -> FTDI RX (Pin D4)

  // Onboard Status LEDs (3-bit status only)
  output logic [2:0] led_o        // [0]: TX busy, [1]: Done, [2]: UART IRQ
);

  // ---------------------------------------------------------------------------
  // Local Parameters & Constants
  // ---------------------------------------------------------------------------
  localparam int unsigned InW = PhiInt + AngFrac + 1; // 16-bit Q3.13

  // AXI Uartlite Register Offsets
  localparam logic [3:0] UartRxFifoAddr = 4'h0; // 0x0: Receive Data FIFO
  localparam logic [3:0] UartTxFifoAddr = 4'h4; // 0x4: Transmit Data FIFO
  localparam logic [3:0] UartStatAddr   = 4'h8; // 0x8: Status Register

  // Host PC Command Bytes
  localparam logic [7:0] CmdNop  = 8'h00; // No-op / clear done flag
  localparam logic [7:0] CmdCalc = 8'h01; // Compute sin/cos for Q3.13 angle

  // Internal AXI4-Lite Master FSM States
  typedef enum logic [2:0] {
    StIdle     = 3'd0,
    StWaitStat = 3'd1,
    StReadRx   = 3'd2,
    StWaitRx   = 3'd3,
    StWriteTx  = 3'd4,
    StWaitTx   = 3'd5
  } axi_state_e;

  // ---------------------------------------------------------------------------
  // Internal Signals
  // ---------------------------------------------------------------------------
  // 2-FF Reset Synchronizer (async-assert, sync-deassert)
  (* ASYNC_REG = "TRUE" *) logic [1:0] rst_sync_q;
  logic                                rst_sync_n;

  // CORDIC Core output interface signals
  logic                    cordic_valid_out;
  logic signed [Width-1:0] cordic_cos_out;
  logic signed [Width-1:0] cordic_sin_out;

  // Status & TX Packet Request Flags
  logic                    done_flag_d, done_flag_q;
  logic                    tx_req_d,    tx_req_q;

  // Internal AXI4-Lite Bus connected to axi_uartlite_0
  logic [3:0]              axi_awaddr_d,  axi_awaddr_q;
  logic                    axi_awvalid_d, axi_awvalid_q;
  logic                    axi_awready;
  logic [31:0]             axi_wdata_d,   axi_wdata_q;
  logic                    axi_wvalid_d,  axi_wvalid_q;
  logic                    axi_wready;
  logic [1:0]              axi_bresp;
  logic                    axi_bvalid;
  logic                    axi_bready_d,  axi_bready_q;
  logic [3:0]              axi_araddr_d,  axi_araddr_q;
  logic                    axi_arvalid_d, axi_arvalid_q;
  logic                    axi_arready;
  logic [31:0]             axi_rdata;
  logic [1:0]              axi_rresp;
  logic                    axi_rvalid;
  logic                    axi_rready_d,  axi_rready_q;
  logic                    uart_irq;

  // UART RX 3-Byte Command Frame Parser & TX 4-Byte Packet Shifter
  axi_state_e              state_d,       state_q;
  logic [1:0]              rx_byte_cnt_d, rx_byte_cnt_q;
  logic [15:0]             rx_frame_d,    rx_frame_q;

  logic signed [InW-1:0]   uart_phi_d,    uart_phi_q;
  logic                    uart_start_d,  uart_start_q;

  logic [2:0]              tx_byte_cnt_d, tx_byte_cnt_q;
  logic [31:0]             tx_shift_d,    tx_shift_q;

  // ---------------------------------------------------------------------------
  // 1. 2-FF Async-Assert / Sync-Deassert Reset Synchronizer
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rst_sync_q <= 2'b00;
    end else begin
      rst_sync_q <= {rst_sync_q[0], 1'b1};
    end
  end

  assign rst_sync_n = rst_sync_q[1];

  // ---------------------------------------------------------------------------
  // 2. Direct Instantiation of Xilinx AXI Uartlite IP
  // ---------------------------------------------------------------------------
  axi_uartlite_0 u_axi_uartlite (
    .s_axi_aclk    (clk_i),
    .s_axi_aresetn (rst_sync_n),
    .interrupt     (uart_irq),
    .s_axi_awaddr  (axi_awaddr_q),
    .s_axi_awvalid (axi_awvalid_q),
    .s_axi_awready (axi_awready),
    .s_axi_wdata   (axi_wdata_q),
    .s_axi_wstrb   (4'b1111),
    .s_axi_wvalid  (axi_wvalid_q),
    .s_axi_wready  (axi_wready),
    .s_axi_bresp   (axi_bresp),
    .s_axi_bvalid  (axi_bvalid),
    .s_axi_bready  (axi_bready_q),
    .s_axi_araddr  (axi_araddr_q),
    .s_axi_arvalid (axi_arvalid_q),
    .s_axi_arready (axi_arready),
    .s_axi_rdata   (axi_rdata),
    .s_axi_rresp   (axi_rresp),
    .s_axi_rvalid  (axi_rvalid),
    .s_axi_rready  (axi_rready_q),
    .rx            (uart_rx_i),
    .tx            (uart_tx_o)
  );

  // ---------------------------------------------------------------------------
  // 3. 16-bit CORDIC Core Instantiation (Direct UART Angle Drive)
  // ---------------------------------------------------------------------------
  cordic_pipeline #(
    .WIDTH      (Width),
    .FRAC       (Frac),
    .ANG_FRAC   (AngFrac),
    .PHI_INT    (PhiInt),
    .ITERATIONS (Iterations),
    .PIPE_STEP  (PipeStep),
    .GUARD      (Guard)
  ) u_cordic_core (
    .clk       (clk_i),
    .rst_n     (rst_sync_n),
    .valid_in  (uart_start_q),
    .phi_in    (uart_phi_q),
    .valid_out (cordic_valid_out),
    .cos_out   (cordic_cos_out),
    .sin_out   (cordic_sin_out)
  );

  // ---------------------------------------------------------------------------
  // 4. Internal AXI4-Lite Master FSM (Drives AXI Uartlite RX & TX)
  // ---------------------------------------------------------------------------
  always_comb begin
    state_d       = state_q;
    axi_awaddr_d  = axi_awaddr_q;
    axi_awvalid_d = axi_awvalid_q;
    axi_wdata_d   = axi_wdata_q;
    axi_wvalid_d  = axi_wvalid_q;
    axi_bready_d  = axi_bready_q;
    axi_araddr_d  = axi_araddr_q;
    axi_arvalid_d = axi_arvalid_q;
    axi_rready_d  = axi_rready_q;

    rx_byte_cnt_d = rx_byte_cnt_q;
    rx_frame_d    = rx_frame_q;

    uart_phi_d    = uart_phi_q;
    uart_start_d  = 1'b0;

    tx_byte_cnt_d = tx_byte_cnt_q;
    tx_shift_d    = tx_shift_q;
    tx_req_d      = tx_req_q;

    done_flag_d   = done_flag_q;

    // Schedule 4-byte UART TX packet upon valid CORDIC output
    if (cordic_valid_out) begin
      done_flag_d = 1'b1;
      if (!tx_req_q) begin
        tx_req_d      = 1'b1;
        tx_byte_cnt_d = 3'd4;
        tx_shift_d    = {cordic_cos_out, cordic_sin_out};
      end
    end

    // AXI4-Lite Master State Machine
    unique case (state_q)
      StIdle: begin
        axi_araddr_d  = UartStatAddr;
        axi_arvalid_d = 1'b1;
        axi_rready_d  = 1'b1;
        state_d       = StWaitStat;
      end

      StWaitStat: begin
        if (axi_arvalid_q && axi_arready) begin
          axi_arvalid_d = 1'b0;
        end
        if (axi_rvalid && axi_rready_q) begin
          axi_rready_d = 1'b0;
          // Priority 1: Read incoming command bytes from Host PC (RX_VALID = bit 0)
          if (axi_rdata[0]) begin
            state_d = StReadRx;
          // Priority 2: Send queued result bytes to Host PC if TX FIFO not full (!bit 3)
          end else if (tx_req_q && !axi_rdata[3]) begin
            state_d = StWriteTx;
          end else begin
            state_d = StIdle;
          end
        end
      end

      StReadRx: begin
        axi_araddr_d  = UartRxFifoAddr;
        axi_arvalid_d = 1'b1;
        axi_rready_d  = 1'b1;
        state_d       = StWaitRx;
      end

      StWaitRx: begin
        if (axi_arvalid_q && axi_arready) begin
          axi_arvalid_d = 1'b0;
        end
        if (axi_rvalid && axi_rready_q) begin
          axi_rready_d = 1'b0;
          rx_frame_d   = {rx_frame_q[7:0], axi_rdata[7:0]};

          if (rx_byte_cnt_q == 2'd2) begin
            rx_byte_cnt_d = 2'd0;
            // Decode 3-byte command frame: Byte 0=Cmd in rx_frame_q[15:8],
            // 16-bit Angle_Q3_13 in rx_frame_d
            unique case (rx_frame_q[15:8])
              CmdCalc: begin
                uart_phi_d   = signed'(rx_frame_d);
                uart_start_d = 1'b1;
                done_flag_d  = 1'b0;
              end
              CmdNop: begin
                done_flag_d  = 1'b0;
              end
              default: begin
                // Unknown opcode: ignore safely (no uart_start_d, no TX packet)
              end
            endcase
          end else begin
            rx_byte_cnt_d = rx_byte_cnt_q + 2'd1;
          end
          state_d = StIdle;
        end
      end

      StWriteTx: begin
        axi_awaddr_d  = UartTxFifoAddr;
        axi_awvalid_d = 1'b1;
        axi_wdata_d   = {24'd0, tx_shift_q[31:24]};
        axi_wvalid_d  = 1'b1;
        axi_bready_d  = 1'b1;
        state_d       = StWaitTx;
      end

      StWaitTx: begin
        if (axi_awvalid_q && axi_awready) begin
          axi_awvalid_d = 1'b0;
        end
        if (axi_wvalid_q && axi_wready) begin
          axi_wvalid_d = 1'b0;
        end
        if (axi_bvalid && axi_bready_q) begin
          axi_bready_d = 1'b0;
          tx_shift_d   = {tx_shift_q[23:0], 8'd0};
          if (tx_byte_cnt_q == 3'd1) begin
            tx_byte_cnt_d = 3'd0;
            tx_req_d      = 1'b0;
          end else begin
            tx_byte_cnt_d = tx_byte_cnt_q - 3'd1;
          end
          state_d = StIdle;
        end
      end

      default: begin
        state_d = StIdle;
      end
    endcase
  end

  // ---------------------------------------------------------------------------
  // 5. Sequential Logic (Synchronized Reset Release via rst_sync_n)
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_sync_n) begin
    if (!rst_sync_n) begin
      done_flag_q   <= 1'b0;
      tx_req_q      <= 1'b0;
      state_q       <= StIdle;
      axi_awvalid_q <= 1'b0;
      axi_wvalid_q  <= 1'b0;
      axi_bready_q  <= 1'b0;
      axi_arvalid_q <= 1'b0;
      axi_rready_q  <= 1'b0;
      rx_byte_cnt_q <= 2'd0;
      uart_start_q  <= 1'b0;
      tx_byte_cnt_q <= 3'd0;
    end else begin
      done_flag_q   <= done_flag_d;
      tx_req_q      <= tx_req_d;
      state_q       <= state_d;
      axi_awvalid_q <= axi_awvalid_d;
      axi_wvalid_q  <= axi_wvalid_d;
      axi_bready_q  <= axi_bready_d;
      axi_arvalid_q <= axi_arvalid_d;
      axi_rready_q  <= axi_rready_d;
      rx_byte_cnt_q <= rx_byte_cnt_d;
      uart_start_q  <= uart_start_d;
      tx_byte_cnt_q <= tx_byte_cnt_d;
    end
  end

  always_ff @(posedge clk_i) begin
    axi_awaddr_q <= axi_awaddr_d;
    axi_wdata_q  <= axi_wdata_d;
    axi_araddr_q <= axi_araddr_d;
    rx_frame_q   <= rx_frame_d;
    uart_phi_q   <= uart_phi_d;
    tx_shift_q   <= tx_shift_d;
  end

  // ---------------------------------------------------------------------------
  // 6. Onboard Status LEDs (Only 3 Status Bits)
  // ---------------------------------------------------------------------------
  assign led_o[0] = tx_req_q;     // LD0: TX busy (packet queued/waiting TX FIFO)
  assign led_o[1] = done_flag_q;  // LD1: Valid CORDIC result ready
  assign led_o[2] = uart_irq;     // LD2: UART activity interrupt

endmodule : cordic_top_nexys7
