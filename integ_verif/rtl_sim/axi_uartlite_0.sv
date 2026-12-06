//-----------------------------------------------------------------------------
// Behavioral simulation model for Xilinx axi_uartlite_0
// Implements AXI4-Lite Slave (0x0 RX FIFO, 0x4 TX FIFO, 0x8 Status) + UART 8N1
//-----------------------------------------------------------------------------
`timescale 1ns/1ps

module axi_uartlite_0 #(
  parameter int unsigned CLKS_PER_BIT = 16,
  parameter int unsigned FIFO_DEPTH   = 16
) (
  input  logic        s_axi_aclk,
  input  logic        s_axi_aresetn,
  output logic        interrupt,

  // AXI4-Lite Write Address Channel
  input  logic [3:0]  s_axi_awaddr,
  input  logic        s_axi_awvalid,
  output logic        s_axi_awready,

  // AXI4-Lite Write Data Channel
  input  logic [31:0] s_axi_wdata,
  input  logic [3:0]  s_axi_wstrb,
  input  logic        s_axi_wvalid,
  output logic        s_axi_wready,

  // AXI4-Lite Write Response Channel
  output logic [1:0]  s_axi_bresp,
  output logic        s_axi_bvalid,
  input  logic        s_axi_bready,

  // AXI4-Lite Read Address Channel
  input  logic [3:0]  s_axi_araddr,
  input  logic        s_axi_arvalid,
  output logic        s_axi_arready,

  // AXI4-Lite Read Data Channel
  output logic [31:0] s_axi_rdata,
  output logic [1:0]  s_axi_rresp,
  output logic        s_axi_rvalid,
  input  logic        s_axi_rready,

  // Physical UART Serial Pins
  input  logic        rx,
  output logic        tx
);

  // Testbench-controllable knobs (for TP2 wait-states & TP8 TX FIFO full)
  int cfg_wait_cycles = 0;
  bit force_tx_full   = 1'b0;

  // ---------------------------------------------------------------------------
  // 16-Entry Ring Buffers (Separate WR/RD pointers to avoid multi-drivers)
  // ---------------------------------------------------------------------------
  logic [7:0] rx_mem [0:FIFO_DEPTH-1];
  logic [4:0] rx_wr_ptr_q, rx_rd_ptr_q;
  logic       rx_empty, rx_full;

  logic [7:0] tx_mem [0:FIFO_DEPTH-1];
  logic [4:0] tx_wr_ptr_q, tx_rd_ptr_q;
  logic       tx_empty, tx_full;

  assign rx_empty = (rx_wr_ptr_q == rx_rd_ptr_q);
  assign rx_full  = (rx_wr_ptr_q[4] != rx_rd_ptr_q[4]) && (rx_wr_ptr_q[3:0] == rx_rd_ptr_q[3:0]);

  assign tx_empty = (tx_wr_ptr_q == tx_rd_ptr_q);
  assign tx_full  = (tx_wr_ptr_q[4] != tx_rd_ptr_q[4]) && (tx_wr_ptr_q[3:0] == tx_rd_ptr_q[3:0]);

  assign interrupt = ~rx_empty;

  // ---------------------------------------------------------------------------
  // UART RX Deserializer (8N1, LSB-first) -> Writes rx_mem
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    UartRxIdle  = 2'd0,
    UartRxStart = 2'd1,
    UartRxData  = 2'd2,
    UartRxStop  = 2'd3
  } uart_rx_st_e;

  uart_rx_st_e uart_rx_st_q;
  int          rx_baud_cnt_q;
  logic [2:0]  rx_bit_idx_q;
  logic [7:0]  rx_shift_q;
  logic        rx_sync1_q, rx_sync2_q;

  always_ff @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
    if (!s_axi_aresetn) begin
      rx_sync1_q    <= 1'b1;
      rx_sync2_q    <= 1'b1;
      uart_rx_st_q  <= UartRxIdle;
      rx_baud_cnt_q <= 0;
      rx_bit_idx_q  <= 3'd0;
      rx_shift_q    <= 8'd0;
      rx_wr_ptr_q   <= 5'd0;
    end else begin
      rx_sync1_q <= rx;
      rx_sync2_q <= rx_sync1_q;

      unique case (uart_rx_st_q)
        UartRxIdle: begin
          rx_baud_cnt_q <= 0;
          rx_bit_idx_q  <= 3'd0;
          if (rx_sync2_q == 1'b0) begin
            uart_rx_st_q <= UartRxStart;
          end
        end

        UartRxStart: begin
          if (rx_baud_cnt_q == (CLKS_PER_BIT / 2) - 1) begin
            if (rx_sync2_q == 1'b0) begin
              rx_baud_cnt_q <= 0;
              uart_rx_st_q  <= UartRxData;
            end else begin
              uart_rx_st_q <= UartRxIdle;
            end
          end else begin
            rx_baud_cnt_q <= rx_baud_cnt_q + 1;
          end
        end

        UartRxData: begin
          if (rx_baud_cnt_q == CLKS_PER_BIT - 1) begin
            rx_baud_cnt_q            <= 0;
            rx_shift_q[rx_bit_idx_q] <= rx_sync2_q;
            if (rx_bit_idx_q == 3'd7) begin
              uart_rx_st_q <= UartRxStop;
            end else begin
              rx_bit_idx_q <= rx_bit_idx_q + 3'd1;
            end
          end else begin
            rx_baud_cnt_q <= rx_baud_cnt_q + 1;
          end
        end

        UartRxStop: begin
          if (rx_baud_cnt_q == CLKS_PER_BIT - 1) begin
            uart_rx_st_q <= UartRxIdle;
            if (rx_sync2_q == 1'b1 && !rx_full) begin
              rx_mem[rx_wr_ptr_q[3:0]] <= rx_shift_q;
              rx_wr_ptr_q              <= rx_wr_ptr_q + 5'd1;
            end
          end else begin
            rx_baud_cnt_q <= rx_baud_cnt_q + 1;
          end
        end

        default: uart_rx_st_q <= UartRxIdle;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // UART TX Serializer (8N1, LSB-first) <- Reads tx_mem
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    UartTxIdle  = 2'd0,
    UartTxStart = 2'd1,
    UartTxData  = 2'd2,
    UartTxStop  = 2'd3
  } uart_tx_st_e;

  uart_tx_st_e uart_tx_st_q;
  int          tx_baud_cnt_q;
  logic [2:0]  tx_bit_idx_q;
  logic [7:0]  tx_shift_q;

  always_ff @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
    if (!s_axi_aresetn) begin
      uart_tx_st_q  <= UartTxIdle;
      tx_baud_cnt_q <= 0;
      tx_bit_idx_q  <= 3'd0;
      tx_shift_q    <= 8'd0;
      tx_rd_ptr_q   <= 5'd0;
      tx            <= 1'b1;
    end else begin
      unique case (uart_tx_st_q)
        UartTxIdle: begin
          tx            <= 1'b1;
          tx_baud_cnt_q <= 0;
          tx_bit_idx_q  <= 3'd0;
          if (!tx_empty) begin
            tx_shift_q   <= tx_mem[tx_rd_ptr_q[3:0]];
            tx_rd_ptr_q  <= tx_rd_ptr_q + 5'd1;
            uart_tx_st_q <= UartTxStart;
          end
        end

        UartTxStart: begin
          tx <= 1'b0;
          if (tx_baud_cnt_q == CLKS_PER_BIT - 1) begin
            tx_baud_cnt_q <= 0;
            uart_tx_st_q  <= UartTxData;
          end else begin
            tx_baud_cnt_q <= tx_baud_cnt_q + 1;
          end
        end

        UartTxData: begin
          tx <= tx_shift_q[tx_bit_idx_q];
          if (tx_baud_cnt_q == CLKS_PER_BIT - 1) begin
            tx_baud_cnt_q <= 0;
            if (tx_bit_idx_q == 3'd7) begin
              uart_tx_st_q <= UartTxStop;
            end else begin
              tx_bit_idx_q <= tx_bit_idx_q + 3'd1;
            end
          end else begin
            tx_baud_cnt_q <= tx_baud_cnt_q + 1;
          end
        end

        UartTxStop: begin
          tx <= 1'b1;
          if (tx_baud_cnt_q == CLKS_PER_BIT - 1) begin
            tx_baud_cnt_q <= 0;
            uart_tx_st_q  <= UartTxIdle;
          end else begin
            tx_baud_cnt_q <= tx_baud_cnt_q + 1;
          end
        end

        default: uart_tx_st_q <= UartTxIdle;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // AXI4-Lite Read Channel FSM
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    AxiRdIdle = 2'd0,
    AxiRdWait = 2'd1,
    AxiRdResp = 2'd2
  } axi_rd_st_e;

  axi_rd_st_e  axi_rd_st_q;
  int          rd_wait_cnt_q;
  logic [3:0]  rd_addr_q;

  always_ff @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
    if (!s_axi_aresetn) begin
      axi_rd_st_q   <= AxiRdIdle;
      rd_wait_cnt_q <= 0;
      rd_addr_q     <= 4'd0;
      s_axi_arready <= 1'b0;
      s_axi_rvalid  <= 1'b0;
      s_axi_rdata   <= 32'd0;
      s_axi_rresp   <= 2'b00;
      rx_rd_ptr_q   <= 5'd0;
    end else begin
      unique case (axi_rd_st_q)
        AxiRdIdle: begin
          s_axi_rvalid <= 1'b0;
          if (s_axi_arvalid && !s_axi_arready) begin
            if (rd_wait_cnt_q >= cfg_wait_cycles) begin
              s_axi_arready <= 1'b1;
              rd_addr_q     <= s_axi_araddr;
              rd_wait_cnt_q <= 0;
            end else begin
              rd_wait_cnt_q <= rd_wait_cnt_q + 1;
            end
          end else if (s_axi_arvalid && s_axi_arready) begin
            s_axi_arready <= 1'b0;
            rd_wait_cnt_q <= 0;
            axi_rd_st_q   <= AxiRdWait;
          end else begin
            s_axi_arready <= 1'b0;
            rd_wait_cnt_q <= 0;
          end
        end

        AxiRdWait: begin
          if (rd_wait_cnt_q >= cfg_wait_cycles) begin
            rd_wait_cnt_q <= 0;
            s_axi_rvalid  <= 1'b1;
            s_axi_rresp   <= 2'b00;
            unique case (rd_addr_q)
              4'h0: begin
                if (!rx_empty) begin
                  s_axi_rdata <= {24'd0, rx_mem[rx_rd_ptr_q[3:0]]};
                  rx_rd_ptr_q <= rx_rd_ptr_q + 5'd1;
                end else begin
                  s_axi_rdata <= 32'd0;
                end
              end
              4'h8: begin
                s_axi_rdata <= {28'd0, (tx_full || force_tx_full), tx_empty, rx_full, ~rx_empty};
              end
              default: s_axi_rdata <= 32'd0;
            endcase
            axi_rd_st_q <= AxiRdResp;
          end else begin
            rd_wait_cnt_q <= rd_wait_cnt_q + 1;
          end
        end

        AxiRdResp: begin
          if (s_axi_rvalid && s_axi_rready) begin
            s_axi_rvalid <= 1'b0;
            axi_rd_st_q  <= AxiRdIdle;
          end
        end

        default: axi_rd_st_q <= AxiRdIdle;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // AXI4-Lite Write Channel FSM
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    AxiWrIdle = 2'd0,
    AxiWrWait = 2'd1,
    AxiWrResp = 2'd2
  } axi_wr_st_e;

  axi_wr_st_e  axi_wr_st_q;
  int          aw_wait_cnt_q, w_wait_cnt_q, b_wait_cnt_q;
  logic        aw_done_q, w_done_q;
  logic [3:0]  wr_addr_q;
  logic [31:0] wr_data_q;

  always_ff @(posedge s_axi_aclk or negedge s_axi_aresetn) begin
    if (!s_axi_aresetn) begin
      axi_wr_st_q   <= AxiWrIdle;
      aw_wait_cnt_q <= 0;
      w_wait_cnt_q  <= 0;
      b_wait_cnt_q  <= 0;
      aw_done_q     <= 1'b0;
      w_done_q      <= 1'b0;
      wr_addr_q     <= 4'd0;
      wr_data_q     <= 32'd0;
      s_axi_awready <= 1'b0;
      s_axi_wready  <= 1'b0;
      s_axi_bvalid  <= 1'b0;
      s_axi_bresp   <= 2'b00;
      tx_wr_ptr_q   <= 5'd0;
    end else begin
      unique case (axi_wr_st_q)
        AxiWrIdle: begin
          s_axi_bvalid <= 1'b0;

          // Independent AW handshake (supports wait-states)
          if (!aw_done_q) begin
            if (s_axi_awvalid && s_axi_awready) begin
              s_axi_awready <= 1'b0;
              aw_done_q     <= 1'b1;
              wr_addr_q     <= s_axi_awaddr;
              aw_wait_cnt_q <= 0;
            end else if (s_axi_awvalid && !s_axi_awready) begin
              if (aw_wait_cnt_q >= cfg_wait_cycles) begin
                s_axi_awready <= 1'b1;
              end else begin
                aw_wait_cnt_q <= aw_wait_cnt_q + 1;
              end
            end else begin
              s_axi_awready <= 1'b0;
              aw_wait_cnt_q <= 0;
            end
          end

          // Independent W handshake (staggered by +1 when wait_cycles > 0)
          if (!w_done_q) begin
            if (s_axi_wvalid && s_axi_wready) begin
              s_axi_wready <= 1'b0;
              w_done_q     <= 1'b1;
              wr_data_q    <= s_axi_wdata;
              w_wait_cnt_q <= 0;
            end else if (s_axi_wvalid && !s_axi_wready) begin
              if (w_wait_cnt_q >= (cfg_wait_cycles + (cfg_wait_cycles > 0 ? 1 : 0))) begin
                s_axi_wready <= 1'b1;
              end else begin
                w_wait_cnt_q <= w_wait_cnt_q + 1;
              end
            end else begin
              s_axi_wready <= 1'b0;
              w_wait_cnt_q <= 0;
            end
          end

          // Both channels latched
          if ((aw_done_q || (s_axi_awvalid && s_axi_awready)) &&
              (w_done_q  || (s_axi_wvalid  && s_axi_wready))) begin
            axi_wr_st_q  <= AxiWrWait;
            b_wait_cnt_q <= 0;
          end
        end

        AxiWrWait: begin
          aw_done_q <= 1'b0;
          w_done_q  <= 1'b0;
          if (b_wait_cnt_q >= cfg_wait_cycles) begin
            b_wait_cnt_q <= 0;
            if (wr_addr_q == 4'h4 && !tx_full && s_axi_wstrb[0]) begin
              tx_mem[tx_wr_ptr_q[3:0]] <= wr_data_q[7:0];
              tx_wr_ptr_q              <= tx_wr_ptr_q + 5'd1;
            end
            s_axi_bvalid <= 1'b1;
            s_axi_bresp  <= 2'b00;
            axi_wr_st_q  <= AxiWrResp;
          end else begin
            b_wait_cnt_q <= b_wait_cnt_q + 1;
          end
        end

        AxiWrResp: begin
          if (s_axi_bvalid && s_axi_bready) begin
            s_axi_bvalid <= 1'b0;
            axi_wr_st_q  <= AxiWrIdle;
          end
        end

        default: axi_wr_st_q <= AxiWrIdle;
      endcase
    end
  end

endmodule
