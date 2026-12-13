module uart_tx_ascii_16bit (
    input wire clk,               // Xung clock hệ thống 100 MHz
    input wire rst_n,             // Reset tích cực thấp
    input wire [16:0] data_in,    // Dữ liệu 16-bit cần truyền
    input wire tx_start,          // Xung kích hoạt truyền (1 chu kỳ clk)
    output reg uart_tx,           // Chân vật lý UART TX ra ngoài Kit
    output reg tx_busy            // Báo bận, logic 1 khi đang truyền chuỗi
);

    // --- 1. TÍNH TOÁN BAUD RATE (100MHz / 9600 = 10416) ---
    localparam CLK_PER_BIT = 10416;
    
    reg [13:0] clk_cnt;
    reg [3:0]  bit_index;
    reg [7:0]  tx_shift_reg;
    reg        tx_active;
    reg        tx_done;

    // Mạch phát UART 8-bit cơ bản (Sub-module tích hợp)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            uart_tx      <= 1'b1;
            clk_cnt      <= 0;
            bit_index    <= 0;
            tx_active    <= 1'b0;
            tx_done      <= 1'b0;
        end else begin
            tx_done <= 1'b0;
            if (!tx_active) begin
                uart_tx <= 1'b1;
                clk_cnt <= 0;
                bit_index <= 0;
            end else begin
                if (clk_cnt < CLK_PER_BIT - 1) begin
                    clk_cnt <= clk_cnt + 1;
                end else begin
                    clk_cnt <= 0;
                    if (bit_index == 0) begin
                        uart_tx   <= 1'b0; // Start bit
                        bit_index <= bit_index + 1;
                    end else if (bit_index <= 8) begin
                        uart_tx   <= tx_shift_reg[0]; // Data bits (LSB first)
                        tx_shift_reg <= tx_shift_reg >> 1;
                        bit_index <= bit_index + 1;
                    end else begin
                        uart_tx   <= 1'b1; // Stop bit
                        tx_active <= 1'b0;
                        tx_done   <= 1'b1; // Hoàn thành phát 1 Byte
                    end
                end
            end
        end
    end

    // --- 2. BỘ MÁY TRẠNG THÁI (FSM) ĐÓNG GÓI CHUỖI ASCII ---
    localparam ST_IDLE       = 3'd0,
               ST_CONVERT    = 3'd1,
               ST_SEND_BYTE  = 3'd2,
               ST_WAIT_BYTE  = 3'd3,
               ST_NEXT_CHAR  = 3'd4;

    reg [2:0] state;
    reg [3:0] char_index;     // Chỉ số ký tự trong chuỗi (0 đến 5)
    reg [7:0] ascii_buffer [0:5]; // Bộ đệm chứa 6 ký tự ASCII (4 hex chars + \r + \n)
    reg [3:0] hex_digit;      // Biến tạm trích xuất 4-bit

    // Hàm chuyển đổi từ giá trị 4-bit Hex sang mã ASCII 8-bit tương ứng
    function [7:0] to_ascii;
        input [3:0] digit;
        begin
            to_ascii = (digit < 10) ? (8'h30 + digit) : (8'h37 + digit);
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= ST_IDLE;
            tx_busy      <= 1'b0;
            char_index   <= 0;
            tx_active    <= 1'b0;
            tx_shift_reg <= 8'h00;
        end else begin
            case (state)
                ST_IDLE: begin
                    if (tx_start) begin
                        tx_busy <= 1'b1;
                        state   <= ST_CONVERT;
                    end else begin
                        tx_busy <= 1'b0;
                    end
                end

                ST_CONVERT: begin
                    // Tách từ 16-bit ra thành các ký tự ASCII hiển thị dạng Hex
                    ascii_buffer[0] <= to_ascii(data_in[15:12]); // Ký tự thứ 1 (MSB)
                    ascii_buffer[1] <= to_ascii(data_in[11:8]);  // Ký tự thứ 2
                    ascii_buffer[2] <= to_ascii(data_in[7:4]);   // Ký tự thứ 3
                    ascii_buffer[3] <= to_ascii(data_in[3:0]);   // Ký tự thứ 4 (LSB)
                    ascii_buffer[4] <= 8'h0D;                    // Ký tự '\r' (Carriage Return)
                    ascii_buffer[5] <= 8'h0A;                    // Ký tự '\n' (Line Feed)
                    char_index      <= 0;
                    state           <= ST_SEND_BYTE;
                end

                ST_SEND_BYTE: begin
                    // Nạp byte ASCII hiện tại vào thanh ghi dịch của bộ phát
                    tx_shift_reg <= ascii_buffer[char_index];
                    tx_active    <= 1'b1; // Kích hoạt bộ phát 8-bit hoạt động
                    state        <= ST_WAIT_BYTE;
                end

                ST_WAIT_BYTE: begin
                    // Chờ cho đến khi bộ phát 8-bit báo đã truyền xong (tx_done)
                    if (tx_done) begin
                        state <= ST_NEXT_CHAR;
                    end
                end

                ST_NEXT_CHAR: begin
                    if (char_index == 5) begin
                        // Đã truyền xong toàn bộ chuỗi 6 ký tự
                        tx_busy <= 1'b0;
                        state   <= ST_IDLE;
                    end else begin
                        // Chuyển sang ký tự ASCII tiếp theo
                        char_index <= char_index + 1;
                        state      <= ST_SEND_BYTE;
                    end
                end
                
                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
