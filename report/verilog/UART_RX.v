module uart_rx_ascii_16bit (
    input wire clk,               // Xung clock hệ thống 100 MHz
    input wire rst_n,             // Reset tích cực thấp
    input wire uart_rx,           // Chân vật lý UART RX từ PC vào Kit
    output reg [15:0] data_out,   // Dữ liệu 16-bit nhị phân giải mã được
    output reg rx_done            // Xung kích hoạt khi nhận đủ chuỗi (1 chu kỳ clk)
);

    // --- 1. TÍNH TOÁN BAUD RATE MẪU (100MHz / 9600 = 10416) ---
    localparam CLK_PER_BIT = 10416;
    
    reg [13:0] clk_cnt;
    reg [3:0]  bit_index;
    reg [7:0]  rx_shift_reg;
    reg        rx_active;
    reg        rx_data_ready;
    reg        uart_rx_d1, uart_rx_d2; // Chống nhiễu tín hiệu RX

    // Đồng bộ hóa chân RX để tránh hiện tượng bất ổn định (Metastability)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            uart_rx_d1 <= 1'b1;
            uart_rx_d2 <= 1'b1;
        end else begin
            uart_rx_d1 <= uart_rx;
            uart_rx_d2 <= uart_rx_d1;
        end
    end

    // Mạch nhận UART 8-bit cơ bản (Sub-module tích hợp)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            clk_cnt       <= 0;
            bit_index     <= 0;
            rx_active     <= 1'b0;
            rx_data_ready <= 1'b0;
        end else begin
            rx_data_ready <= 1'b0;
            if (!rx_active) begin
                if (uart_rx_d2 == 1'b0) begin // Phát hiện Start bit (cạnh xuống)
                    rx_active <= 1'b1;
                    clk_cnt   <= 0;
                    bit_index <= 0;
                end
            end else begin
                if (clk_cnt < CLK_PER_BIT - 1) begin
                    clk_cnt <= clk_cnt + 1;
                end else begin
                    clk_cnt <= 0;
                    if (bit_index == 0) begin // Kiểm tra lại Start bit tại điểm giữa
                        rx_active <= 1'b1;
                        bit_index <= bit_index + 1;
                    end else if (bit_index <= 8) begin // Nhận 8 bit dữ liệu
                        rx_shift_reg <= {uart_rx_d2, rx_shift_reg[7:1]};
                        bit_index    <= bit_index + 1;
                    end else begin // Stop bit
                        rx_active     <= 1'b0;
                        rx_data_ready <= 1'b1; // Đã nhận xong 1 Byte ASCII
                    end
                end
            end
        end
    end

    // --- 2. BỘ MÁY TRẠNG THÁI (FSM) GIẢI MÃ ASCII SANG 16-BIT ---
    reg [2:0] char_cnt;
    reg [15:0] temp_data;
    reg [3:0]  hex_val;
    reg        valid_char;

    // Chuyển mã ASCII (8-bit) sang giá trị số Hex nhị phân (4-bit)
    always @(*) begin
        valid_char = 1'b1;
        if (rx_shift_reg >= 8'h30 && rx_shift_reg <= 8'h39)      // '0' - '9'
            hex_val = rx_shift_reg - 8'h30;
        else if (rx_shift_reg >= 8'h41 && rx_shift_reg <= 8'h46) // 'A' - 'F'
            hex_val = rx_shift_reg - 8'h37;
        else if (rx_shift_reg >= 8'h61 && rx_shift_reg <= 8'h66) // 'a' - 'f'
            hex_val = rx_shift_reg - 8'h57;
        else begin
            hex_val = 4'h0;
            valid_char = 1'b0; // Ký tự không hợp lệ (như Enter, Space...)
        end
    end

    // Xử lý chuỗi ký tự nhập vào
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            data_out   <= 16'h0000;
            rx_done    <= 1'b0;
            char_cnt   <= 0;
            temp_data  <= 16'h0000;
        end else begin
            rx_done <= 1'b0;
            if (rx_data_ready) begin
                if (valid_char && (char_cnt < 4)) begin
                    // Dịch trái bộ đệm dữ liệu tạm thời để chèn tiếp 4-bit Hex vừa nhận
                    temp_data <= {temp_data[11:0], hex_val};
                    char_cnt  <= char_cnt + 1;
                end else if (rx_shift_reg == 8'h0D || rx_shift_reg == 8'h0A) begin // Nhận lệnh Enter ('\r' hoặc '\n')
                    if (char_cnt > 0) begin
                        data_out  <= temp_data;
                        rx_done   <= 1'b1; // Phát xung chốt góc / dữ liệu cho CORDIC
                        char_cnt  <= 0;
                    end
                end else begin
                    // Nếu nhập sai cấu trúc hoặc quá số ký tự, tự động reset bộ đếm chuỗi
                    char_cnt  <= 0;
                end
            end
        end
    end
endmodule
